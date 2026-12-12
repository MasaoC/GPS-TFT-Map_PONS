# PONS — 鳥人間コンテスト向け 人力飛行機用 GPS/GNSS ナビ（航法装置）v7.1
<img width="164" height="193" alt="PONS v7.1P v7.1B の写真" src="https://github.com/user-attachments/assets/bc375770-9032-467d-a24b-8c6a4f4a52d8" />
<img width="240" height="52" alt="PONS ロゴ / PONS logo" src="https://github.com/user-attachments/assets/ffad4b6f-56ef-4505-8b95-28498c59182f" />

**PONS（Pilot Oriented Navigation System）**は、人力飛行機のパイロットが使いやすいことを目標とした航法装置です。琵琶湖の鳥人間コンテストに特化しています。  
鳥人間チームの電装（パイロット用の計器・GPS ナビ）として、地図・対地速度・方位・姿勢・昇降計（バリオ）・風向風速を 1 つの画面と音声で伝えます。
基板（KiCad）・ファームウェア（Arduino）・3D プリントケースのデータをオープンソースで公開しています。  
GPS/GNSS navigation for human-powered aircraft, specialized for the Japan International Birdman Rally at Lake Biwa, Japan. → [English summary](#english-summary)

* **使用実績**：大阪大学 albatross（2024 追走ボート: v3 / 2025 追走ボート: v4 / 2025 機体搭載「白夜」: v5 /
  2026 追走ボート: v6 / 2026 機体搭載「陽還」: v6β）。**2025 年大会優勝。**
* **本ブランチ（`PONSv7.1`）は 2027・2028 年大会向け v7.1 基板専用です。**  
  姿勢センサーを Murata SCH16T-K01（外付け FPC）とし、電源回路の安全対策（Q3/Q4/F1/U10）を施した最新設計です。  
  BNO085 搭載の初代 v7 基板は廃止しました（2026-11-22）。
* **v3〜v6 ブランチが実際にフライト利用した実績のある安定版です。** v7.1 はまだ大会で使っていません。

ファームウェア **1.22**（2026-12-12）。PONS Link の無線形式は `0xC8` です（1.20 までの `0xC4` とは通じません）。送受信機は同じ形式で使用してください。

**大会・試験飛行の当日はこちら → [出発前の READY 確認](#ready-になる条件)**

---

## PONS を導入するメリット

**飛んでいる間の「道具」であり、飛んだあとの「計測器」でもあります。** 当日の誘導と、次期機体の設計の両方に活用できます。

### 鳥人間コンテストに特化している点
* **パイロット中心設計**: 直射日光下（1000ニト高輝度 TFT）や騒音・ペダリング負荷のなかでも、画面を注視せず音声警報だけでコースやバンク角を把握可能。
* **Auto 10km 自動誘導**: プラットホーム離脱から 10km 折り返し、帰還までを距離判定で自動認識・案内（→ [大会本番での使い方](#大会本番での使い方auto-10km-モード)）。
* **機上風向・風速推定**: 対気速度センサー不要で、ピッチ角と対地速度から機上で風向・風速ベクトルをリアルタイム推定（→ [風の推定](#風の推定)）。
* **PONS Link（機体⇄ボート テレメトリ）**: 920MHz 帯 LoRa により、ボート側の受信機へ機体の航法画面・風情報・警報音をリアルタイムで完全ミラーリング（→ [PONS Link](#pons-link機体ボート-テレメトリ無線)）。

### 次期機体の設計へのフィードバック
SD カードのログを付属ツール（`tools/`）で解析し、機体特性の定量評価が可能です。
* **縦の癖**: フゴイド周期の同定、対気速度の分散推定、巡航余裕度の確認。
* **横の癖**: 上反角・ラダー効果に起因するロール／ヨーの固有周期分析。
* **構造荷重の検証**: 巡航中の鉛直加速度（実測最大 +0.18 / −0.25 G、荷重倍数 1.17 / 0.77）から主桁設計荷重を裏付け。

---

## ドキュメント一覧

| ドキュメント | 対象・内容 |
|---|---|
| **[docs 案内](docs/README.md)** | 開発・製作・機能仕様・設計メモ・TODO の一覧 |
| **[PONS_HPA v7.1 説明書](https://docs.google.com/document/d/1KvTG9RTmQfcqMZj5Lb0X9cOWW-vuLJjpPzH3PTkBcsk/)** | **パイロット・ボートマン向け**。操作手順、画面の見方、警告音の意味、大会当日の運用手順（Google Docs） |
| **この README** | **開発者・自作者向け**。アーキテクチャ、設計根拠、ハードウェア構成、SD 構成、解析ツール |

---

## スペック (v7.1)

| 項目 | 仕様 |
|---|---|
| **外形寸法 / 重量** | W59 × H81 × D20 mm / 約 62g（ケース込） |
| **ディスプレイ** | 2.8 インチ **1000 ニト** 高輝度 TFT（Newhaven NHD-2.8-240320AF-CSXP-F）。自動調光対応 |
| **GNSS** | u-blox SAM-M10Q（位置の表示・記録は 2Hz、姿勢推定には 4Hz の速度を使う〔v7.1〕、位置精度 1.5m、AssistNow Autonomous 対応、ファーム ROM SPG 5.10） |
| **気圧センサー** | MS5611（約 40Hz 計測・約 4Hz でバリオ KF へ融合、2Hz SD 記録） |
| **モーションセンサー** | Murata **SCH16T-K01-10**（外付けフレキ、SPI1 250Hz ポーリング） |
| **姿勢推定** | **機上 250Hz ESKF**（GNSS 航跡ヨー注入 ＋ 2Hz 重力観測レベリング） |
| **昇降計（バリオ）** | **KF 融合**（SCH16T 鉛直加速度 ＋ MS5611 気圧高度。デッドバンド ±0.20m/s） |
| **無線 (PONS Link)** | 920MHz LoRa（E220-900T22S(JP)、技適取得済・免許不要、送信 13dBm / 到達実測 **350m**） |
| **バッテリー / 電源** | LiPo 860mAh、USB-C 充電（303mA）。電源スイッチ後段ロードスイッチ Q3、逆接保護 Q4、過電圧保護 U10 |
| **稼働時間** | 輝度 High で約 2.3 時間（推定）。Low は明るさしだいで、昼の屋外 約 3.7 時間・夜や室内 約 7.5 時間（2026-11-22 のログからの推定。満充電から空までの通しの試験はまだ） |
| **ストレージ** | 内蔵 16MB FLASH（W25Q128：ベクタ地図・音声 44 ファイル・起動ロゴ）、microSD（ログ記録） |

---

## 設計と根拠

### 1. 姿勢推定（ESKF: 誤差状態カルマンフィルター）
内蔵フュージョンチップ（BNO085 等）は協調旋回時に比力横成分がゼロになるためロール角を過小評価し、地磁気方位も機体電子機器の影響で 30° 以上狂う課題がありました。  
本システムでは **生のジャイロ・加速度（SCH16T）** と **GNSS 航跡・対地速度** をカルマンフィルター（ESKF）で機上融合しています。
* **初期水平化**: 静止 2 秒間の平均比力から初期ロール・ピッチを決定。
* **初期ヨー注入**: 発進滑走時、対地速度 2 m/s 以上が 1 秒続いたら発進加速の 2D 相関で真方位を注入。相関の門で外れたときは 3 m/s 以上を待って航跡（True Track）から注入（接地中は横滑り角が原理的にゼロのため、航跡＝機首方位）。
* **重力観測（レベリング）**: 準定常直進時（旋回レート小、$\|a\| \approx 1g$）に比力水平成分を 2Hz で観測更新し、GNSS 途絶時でもロール・ピッチの長期ドリフトを防止（実機走行試験で誤差中央値 21.3° → 1.3° に抑制）。

### 2. 風の推定と推定 IAS\*
定常飛行時の揚力平衡式 $L = W = \frac{1}{2}\rho V^2 S C_L$ と揚力傾斜の線形近似から、平均迎角 $\alpha$ [deg] を使って対気速度を推定します。

* **画面の名前は `IAS*`（\* = 35 °C 相当）**。既定の $V_0$・$K$ は 35 °C・1013 hPa の空気密度で決めたので、推定値は TAS ではなく
  「35 °C の空気だったときの速さ」＝ IAS に比例する値（一般的な IAS の約 1.034 倍）。実際の TAS と一致するのは 35 °C・1013 hPa の日だけで、
  15 °C なら実際の TAS は約 3.3 % 遅い。コード・CSV の列（`tas_mps`）・設定のキーの名前は tas のまま（[docs/pons_tas.md](docs/pons_tas.md) §1.1）。

$$V(\alpha) = V_0 \sqrt{\frac{m}{93.8\,\mathrm{kg}}\,\frac{K}{K + \alpha}}$$

* **係数は機体・重量・重心で変わるため、SD カードの `settings.txt` で設定可能**:
  | キー | 意味 | 既定値 | 設定範囲 |
  |---|---|---|---|
  | `airspeed_v0` | $V_0$: 設計総重量のピッチ 0 度での巡航対気速度 [m/s] | 7.07 | 3〜20 |
  | `airspeed_k` | $K$: θ=0 の姿勢から揚力ゼロの姿勢までの角度（取付角 − 零揚力角）[度] | 10.00 | 3〜60 |
  | `airspeed_weight_kg` | 機体・パイロット・装備を含む飛行時総重量 [kg] | 93.80 | 50〜150 |
  | `airspeed_min` | 推定対気速度の下限 [m/s] | 5.80 | 1〜20 |
  | `airspeed_max` | 推定対気速度の上限 [m/s] | 9.90 | 1〜25 |

  Re:PONS の「本体設定 → 推定 IAS\*・風」で総重量を入力すると、設計総重量 93.8 kg に対する重量補正が曲線に反映される。
  `airspeed_min` ≥ `airspeed_max` のときは両方を既定（5.80〜9.90）に戻して log.txt の `ERR airspeed_min ...` に残す。
* α は過去 10 秒の平均ピッチから経路角 γ を引いた、APPLY 基準の平均迎角。$m$ は飛行時総重量。
* $\text{風ベクトル} = \text{対地速度ベクトル} - \text{対気速度ベクトル}$（対気速度の向き＝機首方位）により算出。
  対気速度に IAS\* を使うので、35 °C より寒い日は機首方向に向かい風が強めに出る（7 m/s・15 °C で約 0.2 m/s）。
* ヘッダー右の大きい枠の既定は **推定 IAS\***。IMU/ESKF 画面 1 ページ目、または `settings.txt` の `header_tas:0` で平均迎角（ᾱ）に切り替えられる。
  青い箱に白字で、左に推定を示す `~`。地図の上端の右に平均バー付きの小箱 `IAS*`。地上は数字に白い横線と `GROUND` の札が入る。対地速度 2m/s 以上で札が `WAIT 10s` の残り秒数に変わり、それが 10 秒続くと線も取れる（1m/s 未満が 5 秒続くと線が戻る）。上下限に張り付いたら灰色の箱。
  較正のやり直しが要るときは赤い線と `CALIBRATE`、GNSS の速度が来ていないときは橙の線と `NO GNSS` の札、GNSS は来ているが向きがまだ決まっていない（止まっている間。2〜3m/s 以上で動けば決まる）ときは黄色の線と `YAW ALIGN` の札（平均ピッチの箱も同じ）。
  平均ピッチ `P̄` は地図の瞬間ピッチ `P` のすぐ上。IAS\* の案内の曲線は、横軸が平均迎角 `ᾱ`。
  V/S が欠測中・復帰待ちのときは灰色の箱に `--`。取り付け 1° で約 0.4 m/s ずれます。仕組みと精度は **[docs/pons_tas.md](docs/pons_tas.md)**。
* 旋回中の横滑り角による誤差混入を防ぐため、直進が累計 10 秒以上継続した場合のみ更新。
* `settings.txt` は本体が保存のたびに書き直します（書き込んだコメント行は消えるため、メモは別ファイルに残してください）。
  `settings.new` に書き切り、前の `settings.txt` を `settings.tmp` に退避して入れ替えます。途中で止まり `settings.txt` が無いときは、`settings.tmp` を復元します。

### 3. GNSS の起動を速くする（AssistNow Autonomous）
GNSS の時計と受信した軌道データ（エフェメリス）をバックアップ電池（BT1、MS621FE）で保つので、最後に測位してから約 4 時間以内なら
**起動から数秒で測位** します（ホットスタート）。それより後でも、SAM-M10Q が自律予測した数日先までの衛星軌道（AssistNow Autonomous。ANA）を
BT1 で保つので、最後の測位から約 3 日以内なら多くは速く測位します（データシートは 2 日前のデータで 4 秒。通常のコールドスタートは 23 秒〜、
小さいアンテナや悪い空では数分）。それより後は、時計が残っていても暦を読み直すのでコールドに近くなります。
ANA は BT1 が切れていた起動でも有効のままです（`settings.h` の `GNSS_ANA_OFF_ON_COLD` = 0。切ると SD のデータベースの予測軌道が使われないため）。

- **SD の航法データベース**: 通電中に GNSS の航法データベース（UBX-MGA-DBD）を SD の `gnss_dbd.bin` へ写しておき、起動時に時計が死んでいた
  ときだけ GNSS へ戻します（`gnss_dbd.cpp`。保存は止まっているときだけ）。予測軌道が入っているので、保存から約 3 日以内なら効く見込みです。
  `log.txt` の `GNSS FIXED ... after boot rtc=lost dbd=40/52 resend=52/52 time=14.2s` に、戻した結果と測位までの秒数が出ます。
- **外から時刻を入れる**: 時刻を知らない GNSS は戻したデータベースの一部を断るので、PC につないでいれば Re:PONS が送る PC の時刻を、
  無線では仲間（機体のテレメトリ・ボートの時刻のビーコン）の時刻を、精度つきで GNSS へ入れます（`gnss_dbd_give_time()` 1 か所に集約）。
- **衛星系**: 起動時に GNSS の衛星系の設定（CFG-SIGNAL）を読んで `log.txt` の `GNSS SIGNAL ...` に残します。BeiDou は工場出荷の B1C のまま
  （B1I は GLONASS と同時に使えず、試すと妨害の指標が上がった）。QZSS が使われなかった件はアンテナ（受け方）の問題と分かり、新しい GNSS 基板では測位に使われています
  （2026-11-18 確認。衛星ごとの状態は `GNSS QZSS (...)` の行。[docs/pons_todo_notes.md](docs/pons_todo_notes.md)）。
- **机の上の試験**: USB シリアルの `PONS:DBD,COLD` / `COLDONLY` / `HOT` / `SAVE` / `STATUS`、`COLD,TIME` / `COLDONLY,TIME`
  （[docs/pons_webserial_protocol.md](docs/pons_webserial_protocol.md)）。
- GNSS DETAIL 3 の下の 2 行は受け方の指標です: `RF jam:12 50+:3/60 noise:91 agc:4464`（`50+` は直近 60 秒で妨害の指標 jamInd が 50 以上だった秒数。
  6 以上で橙、18 以上で赤）と `C/N0 top4:30.8 mean:24.7 trk:14`。`log.txt` の `grf` 行と同じ物差しです。

計画と根拠は [docs/pons_ttff_assist_plan.md](docs/pons_ttff_assist_plan.md)。

### 4. PONS Link（機体⇄ボート テレメトリ無線）
* 送信機（機体）から受信機（ボート）へ、**32 バイト固定フレーム**（印 `0xC8`、回転枠は 4 バイト）を送信（テレメトリは下り一方向）。
  グループは A〜D（`settings.txt` の `link_group:B`）。推定 IAS\*・平均迎角・平均ピッチは毎回、風・ヨー精度・ヘッダー設定・状態 3 項目は 4 フレームに 1 回。
* 電波法適合のため、標準ではローワーバンド（CH0/3/6/9/12、SF8、1Hz）を使用し、混雑時はアッパーバンド（CH15/21/27）へ退避可能。
* **GNSS の時刻の助け合い**（2026-11-13〜）: BT1 が切れて GNSS が時刻を知らない機体・ボートへ、時刻を持つ仲間が精度つきで時刻を渡す
  （印 `0x58` の 32 バイトのビーコン）。機体は時刻をもらう間だけ送信の合間も受信し、受信機の WIRELESS 画面に ` TIME?` と出ます。
  機体が上りで変えるのは「GNSS へ時刻を 1 回入れる」ことだけです。`settings.txt` の `link_assist:OFF` で止められます（既定 ON）。
* 詳細は **[docs/pons_link.md](docs/pons_link.md)** を参照してください。

### 5. 対地速度で切り替わるもの（開発者向けの一覧）
対地速度の門の一覧（2026-11-22、1.11 の値）。値と理由は `settings.h` の各定数のコメントが正で、ここは索引です。
門を足す・変えるときはこの表も直してください。**「飛んでいる」の門は 2 m/s、地上へ戻す側は 1 m/s** にそろえてあります
（強い向かい風では対地 2〜3 m/s で飛ぶことがあるため。2 m/s 未満では飛ばない前提）。3 m/s に残っているのは、
間違えると次の飛行まで残るもの（自動ロールトリム）と、間違えると向きが 90°・180° ずれるもの（ヨーを航跡で入れる）だけです。

見る速さの「自機」は自機の GNSS（`gnss_get_own_fix()`。ミラー・デモ・リプレイの値は使わない）、「表示の供給元」は `get_gnss_mps()`
（ミラー中は機体、デモ中は仮の値）、「信用できる GNSS」は ESKF が sAcc などで選んだ測位、「ESKF」は ESKF が積分した速度 `v_` です。

| 対地速度 | 何が起きるか | 続く時間 | 見る速さ | 定数 |
|---|---|---|---|---|
| 0.2 m/s | ESKF が「止まった／動いている」とみなす（加速中は重力へ寄せない門） | — | 信用できる GNSS | `ESKF_ACCEL_GNSS_STOP_MPS` / `ESKF_ACCEL_GNSS_MOVING_MPS`（動いている側は sAcc × `ESKF_ACCEL_GNSS_MOVING_SACC_K` が大きければそちら） |
| 0.2 m/s 以下 | リプレイの「飛行区間のみ」で飛ばす静止の行 | — | CSV の gs | `REPLAY_MIN_GS` |
| 0.3 未満 / 0.6 以上 | 待機中の自動減光に入る／抜ける | 入るのは 30 秒 | 自機（受信機のミラー中は自機と送信機の両方） | `BL_DIM_SPEED_ENTER` / `BL_DIM_SPEED_EXIT` |
| 0.8 m/s | ヨーの 2D 相関（発進加速）の積算を始める | — | 信用できる GNSS | `ESKF_YAW_CORR_MIN_GS_MPS` |
| 1.0 m/s 以下 | 本番前チェックの「止まっている」（準備完了の読み上げ）・GNSS の DBD の吸い出し | 読み上げ 5 秒・DBD 30 秒 | 自機 | `READY_STILL_MPS` |
| 1.0 m/s 以下 | 地上の姿勢チェックと APPLY（水平較正）を受け付ける | — | 表示の供給元（デモ・リプレイ・ミラー中は別の扱い） | `LEVEL_CALIB_MAX_MPS` |
| 1.0 m/s 未満 | ESKF の「地上」（止まっている間の再水平化・ゼロ点の学習など） | — | 信用できる GNSS | `ESKF_GROUND_MAX_GS_MPS` |
| 1.0 m/s 未満 | 推定 IAS\* を地上の横線に戻す | 5 秒 | 表示の供給元 | `TAS_GND_GS_MPS` / `TAS_LAND_HOLD_MS` |
| 1.0 m/s 以下 | 風を捨てる | — | ESKF | `WIND_MIN_SPEED_MPS` |
| 1.5 m/s 超（3·sAcc が大きければそちら） | 移動中: 充電ポップアップを出さない・「SW OFF のまま充電」を見ない | 3 秒（戻るのは 30 秒止まってから） | 自機 | `CHARGE_SW_MOVING_MPS` |
| 2.0 m/s | ナビの警告と表示（コース逸脱の積算・航跡 15° の警告・旋回の音と色・ヘッダーの文字の灰色・Auto 10km の切り替えでコース逸脱の音を 3 分止めるか） | — | 表示の供給元 | `NAV_MIN_GS_MPS` |
| 2.0 m/s 以上 | 地図以外の画面を出したまま動き出したら地図へ戻す（最後のボタン操作から 10 秒たってから。IAS\* 曲線は 60 秒） | 5 秒（IAS\* 曲線は 60 秒） | 自機 | `SCREEN_MOVING_EXIT_GS_MPS` |
| 2.0 m/s 以上 | 推定 IAS\* の「GROUND」の札を外して「WAIT 10s」、続いたら横線も外す | 札はすぐ・線は 10 秒 | 表示の供給元 | `TAS_AIR_GS_MPS` |
| 2.0 m/s 超 | 直進中の風を更新する（表示までにおよそ 10 秒） | — | ESKF | `WIND_UPDATE_MIN_SPEED_MPS` |
| 2.0 m/s 以上 | ヨーを 2D 相関で確定する（相関の門を全部通ったときだけ） | 1 秒 | 信用できる GNSS | `ESKF_YAW_INIT_CORR_MIN_SPEED_MPS` |
| 2.0 m/s 以上 | 受信機（ボート）の自船の方位を出す | — | 自機 | `OWNPOS_TRACK_MIN_MPS` |
| 3.0 m/s 超 | 直進中の自動ロールトリム（覚えた値は SD に残る） | 60 秒の窓が 2 回 | ESKF | `ROLL_TRIM_MIN_SPEED` |
| 3.0 m/s 以上 | ヨーを航跡で入れる（相関で外れたとき）・置き直したあとの方位を航跡で確かめる・止まれないまま動き出したときの水平化 | 1 秒 | 信用できる GNSS | `ESKF_YAW_INIT_MIN_SPEED_MPS` |

---

## 画面仕様と操作

### 画面各部の構成
* **画面上部**: 対地速度 (m/s)、推定 IAS\*（設定で平均迎角 `ᾱ` に切替）、真方位（`TT`）、速度精度（`sAcc`）。
  対地速度と真方位は、GNSS が断線した・fix していない・衛星 0 のとき赤い横線で消し、`NO GNSS` の札を載せる（読まない値。受信モードでは送信機の断線と fix で判断）。
* **画面中央**: 内蔵ベクタ地図（OSM 由来）、現在位置、航跡（緑線、最大 500 点 / 約 25km。跳躍 300m 以上は線引き除外）、パイロン基準線、コース警報アーク（向かうべき方位への赤線円弧）、旋回指示矢印（コースズレ 15° 以上で点滅）。
* **画面右上**: 無線（PONS Link）の強度・役割アイコンと `CH-SF-Group`（無線が ON のとき）。
* **自機アイコンの下（中央）**: ESKF のヨー 3 桁と、その真下にヨー精度（`Y95`）。
* **画面左下**: 平均ピッチ（`P̄`）、瞬時ピッチ（`P`）、ロール（`R`）、自動ロールトリム（`Rtrim`）。
* **画面右下**: 風速（`W`）と風向風速ベクトル矢印（吹いていく方向、色は風速）、風向 3 桁（吹いてくる真方位。矢印の中心）。
  TRACKUP では中央の `Y95` と重ならないよう風速を矢印の上に、NORTHUP では矢印の下に置く。
* **画面下部**: JST 時刻、最大対地速度（MAX GS。2 回連続の小さい方のみ採用）、目的地コース（TC）、目的地直線距離（km）、捕捉衛星数（衛星のアイコンと数字。15 以上で緑、14 以下は橙、4 以下は赤地。0 個は赤地に白字と白地に赤字を交互に点滅。分からないとき（受信を始めた直後・列の無いリプレイ）は灰色のアイコンと `--`）、バッテリー残量（充電中 `CHG`、SW OFF 充電 `SW OFF`、無線ミラー中 `s72r85`）。
* **画面最下部**: ナビゲーションモード（`10K AWAY` / `10K INTO` / `FLY INTO` / `FLY AWAY`）、目的地名、SD 認識状態。

### 設定画面
NAV 画面でスイッチ長押しで入ります。
* 各行の右端のマークが設定状態を示します：**緑の丸＝本番推奨**、**赤の ×＝本番不可（デモやリプレイ等）**、**オレンジの三角＝許容だが既定外**（グレーのハイフンは対象外・OFF）。フッターの電池のマークは充電中が青の丸。**本番フライト前に赤の × が無いことを確認してください**。
* 地図拡大率は NAV 画面でボタンの**ダブルクリック**でも変更可能（標準縮尺 scaleindex=3 / 画面幅約 18km で緑）。
  * **受信モードでは送信機の縮尺に合わせません**（2026-11-12〜。ボートでは機体と違う縮尺で見られます）。
    `Map scale` の行の後ろに送信機の縮尺を `(S: 18km)` と添え、送信機の会場で縮尺が適切なら緑・要変更なら赤・まだ届いていなければ灰の `(S: --)` で出します。受信機自身の行の右端はハイフン（判定しない）です。
* 設定は SD の `settings.txt` に自動保存されますが、**DEMO / REPLAY モードは保存されません**（再起動すれば必ず本番航法へ復帰する安全設計）。
* **`REPLAY/DEMO`** の行から入る画面で、リプレイするファイルとデモの地点（BIWAKO / SHIRAHAMA / KASAOKA / FUJIGAWA / TOKYO / OSAKA）をまとめて選びます。短押しでカーソル移動、長押しで決定（その場で始めて地図画面へ）。先頭の `OFF (Normal GNSS)` でリプレイもデモも止まります。デモとリプレイは同時には使えず、どちらかを始めるともう片方は止まります。ファイルは新しいものが上に並びます（名前の日時 `YYYY-MM-DD_HHMM` の降順。日付で始まらない名前はその下に名前の順。Re:PONS の SD の一覧も同じく新しい日付が上で、日付ごとに見出しが付きます）。
* `Save & Exit >>` は他の行と見分けやすいよう中央に寄せてあります。
* 設定画面を 3 分操作しないと地図へ戻ります。設定画面を含め、**地図以外の画面（IMU/ESKF・GNSS 詳細・VARIO・WIRELESS など）を出したまま動き出すと**（自機の対地速度 2m/s 以上が 5 秒）、地図へ戻ります（降下する 2 音）。受信モードと PC 接続の画面は対象外です。
* **フッター（画面下 3 行）**: 電池（または充電の残り時間）、CPU・気圧センサーの温度、照度センサーと画面の明るさ。
  3 行目は `VEML 123lx  BL 35% AUTO` の形で、照度・いまの点灯率・その決まりを示します（右端のマークは照度センサーが応答していれば緑の丸、無ければ赤の ×）。
  起動画面の後半ページ（無線の結果）の右下にも `VEML:OK 123lx` / `VEML:NG` が出ます。

### READY になる条件

**まず機体で確認します。** NAV でスイッチを長押しすると、設定画面の右上に判定が出ます。

| 今見えている表示 | 次にすること |
|---|---|
| 機体に `NOT READY` | 続く項目名を確認。例えば `USB` なら機体の USB ケーブルを外す。`SCALE` なら下の会場表で縮尺を確認する。 |
| 機体に緑の `READY` | 機体のチェックは完了。初回はそのまま地上で静止し、「準備完了」の音声を確認する。 |
| ボート・ピットに `RX: SD` | ボート・ピットの受信機で SD カードの認識を確認する。 |
| ボート・ピットに `TX CFG: SCALE` | 機体側で地図の縮尺を確認する。受信機の拡大率は自由。 |
| ボート・ピットに `TX CFG: WAIT` | 送信機の設定結果を受信するまで待つ。表示が続けば、受信機の無線画面で無信号・グループ違い・送信機の重複を確認する。 |

待機中の NAV にも不足項目が出ます。`ESKF` や較正の案内が出たときは専用メッセージを確認します。デモ・リプレイは判定対象外です。

#### 1. 会場の設定を合わせる

| 会場 | 目的地（`DEST`） | 航法モード（`MODE`） | 地図の縮尺（`SCALE`） |
|---|---|---|---|
| 琵琶湖の大会 | `PLATHOME` | `Auto 10km` | 標準（画面幅約 18 km）のみ |
| 笠岡の試験飛行 | 同じ会場内。例：`KASAOKA03`、`KASAOKA21` | `Fly into` または `Fly away` | 全6段階で可 |
| 白浜の試験飛行 | 同じ会場内。例：`SHIRAHAMA16`、`SHIRAHAMA34` | `Fly into` または `Fly away` | 全6段階で可 |

笠岡・白浜は、自機の新しい測位が会場中心から半径 5 km 以内にあると自動で選ばれます。目的地も同じ会場の半径 5 km 以内から選びます。測位が古いときと両会場の外では、大会の設定基準を使います。

#### 2. 不足項目を確認する

| 画面の表示 | 機体で確認すること |
|---|---|
| `DEST`・`MODE`・`SCALE` | 上の表どおりに設定し、各行が緑の丸になること。 |
| `VOL`・`SET` | 効果音量 `Volume(SE)` は 30 以上。`SET` はその他の設定行の赤い ×。オレンジの三角は許容範囲。 |
| `GNSS` | 自機が有効な3D測位（`gnssFixOK`）を受け、水平位置精度が 5 m 以内。表示用測位の最終更新から 1.5 秒未満。 |
| `IMU` | SCH16T が応答していること。姿勢表示を OFF にしていても必要。 |
| `ESKF` | 姿勢推定が収束するまで機体を静止させる。 |
| `CALIB` | IMU / ESKF 画面でマウントと較正状態を確認する。 |
| `ATT` | 地上でのロール・ピッチが設定した許容範囲に入っているか確認する。 |
| `USB`・`BATT` | USB を外して電池で動作させる。電池残量は 50% 以上で、過放電ラッチと電源異常がないこと。 |
| `SD` | SD カードを認識し、使用できること。 |
| `LINK` | 送信モードでは無線モジュールが応答し、送信前チェックが実行中・スキップの状態でなく、同じチャンネルに同一または別グループの送信機を検出していないこと。雑音だけの警告は許容。無線 OFF では対象外。 |

`ESKF`・`CALIB`・`ATT` は姿勢機能が ON のときに確認します。

**「準備完了」の音声**は、上の全項目がそろい、自機の対地速度が **1.0 m/s 以下で5秒間**続くと1回鳴ります。時間は新しい測位で確認するため、最後の速度が残ったまま測位が止まっても発報しません。一度鳴った後は、不足が60秒以上続き、再び条件がそろって静止すると読み上げます。

#### 3. 受信機では RX と TX CFG を確認する

| 表示 | 確認している機器と条件 |
|---|---|
| `RX: OK` | 受信機自身の SD と電源が正常で、無線モジュールが応答し、重複のない送信を受信中。照合で送信機の目的地が受信機に見つからなければ `DEST`。電池動作時は残量 50% 以上。USB 給電も可。電源異常・高温充電・過放電ラッチは `BATT`。受信機自身の縮尺は自由。 |
| `TX CFG: OK` | 送信機が会場に応じて判定した目的地・航法モード・効果音量・縮尺・その他の設定がすべて適切。機体の GNSS・IMU・電池などを含む全体の `READY` は機体の設定画面で確認する。 |
| `TX CFG: WAIT` | 送信機の設定結果を確認できていない。起動直後の未受信、無信号、結果の期限切れ、送信機の重複など。 |

「準備完了」の音声は機体で鳴ります。無線データを解析するときは、[TX CFG のビット割り当てと復号例](docs/pons_link.md#tx-cfg-bits)を参照してください。

### 画面の明るさ（バックライト）
輝度スイッチと照度センサー（VEML7700、ケースカバー基板）で決まります。設定画面のフッターの名前で示します。

| 表示 | 条件 | 点灯率 |
|---|---|---|
| `SW BRIGHT` | 輝度スイッチ High | 常に 100%（待機中の減光もしない） |
| `AUTO` | 輝度スイッチ Low・照度センサーあり | 照度の対数で比例。曲線は設定画面の `AUTO Brightness` で選ぶ（下の表）。時定数 2 秒でゆっくり追う |
| `LAST LUX` | 照度センサーが途中で読めなくなった | 最後に読めた照度のまま（昼間に急に暗くしない） |
| `NO SENSOR` | 照度センサーが一度も読めていない | 5% 固定（待機中の減光に入っても表示はこのまま） |
| `IDLE DIM` | 待機中の自動減光（照度センサーがあるとき） | 5%（暗い所では `AUTO` の値を超えない） |

* **`AUTO Brightness`（設定画面。`settings.txt` の `auto_brightness:ECO` / `BRIGHT`、既定は ECO）**:

  | 照度（センサーの読み） | 10 lx | 100 lx | 1000 lx | 20000 lx | 50000 lx 以上 |
  |---|---|---|---|---|---|
  | `Eco` | 19% | 34% | 50% | 70% | 100% |
  | `Bright` | 35% | 68% | 100% | 100% | 100% |

  どちらも 1 lx 以下は 3%。Eco は曇りの昼間（約 20000 lx）を 70% で読めることを基準にしてあります。
  lx は窓越しのセンサーの読みなので照度計とは合いません。合わせるときはフッターの `VEML` の値を見てください（1 万 lx 以上は `21klx` のように k で出ます）。
  照度センサーは約 2900 lx を超えると感度を 1/32 に切り替え、約 12 万 lx まで測ります（1500 lx を下回ると戻す）。
* **待機中の自動減光**: 対地速度 0.3 m/s 未満・IMU が静止・照度が急に下がっていない、の 3 つが 30 秒続くと減光します。ボタン・輝度スイッチ High・対地速度 0.6 m/s 以上・IMU の動き・照度で見た手の動きで即座に戻り、戻ってから最低 30 秒は減光しません。減光中は画面の中央に `DIM MODE` と戻し方（動き出せば自動で戻る・ボタン・本体を叩くか動かす・センサーに手をかざす・輝度スイッチ High）を出します。地図以外の画面では、減光に入ったときの画面の上に重ね、減光の間はその画面を描き直しません（戻ると描き直します）。手の動きは次のどちらかです（変化量 5 lx 以上のときだけ）。
  * かざす: 直近 1 秒の最大から 50% 以上下がった。
  * あおぐ: 直近 1 秒の最大から 30% 以上下がり、そこから 1 秒以内に、いちばん暗い読みから 30% 以上明るくなった。

  照度は上限なしで、50 ms ごとに読んで比べます。20000 lx を超える晴れの日でも、手の影がセンサーにかかれば戻ります。雲の縁は数秒かけて暗くなったままなので、まず反応しません。1〜2 秒で通り過ぎる雲の切れ端では戻ることがありますが、30 秒明るくなるだけです。USB 給電中・リプレイ／デモ中・電源の警告中・地図に通知の箱が出ている間（受信機の NO SIGNAL を含む）は減光しません。
  受信機のミラー中は、上の 3 つに加えて**送信機も止まっている**（fix があって対地速度 0.3 m/s 未満）ことが条件です。送信機が 0.6 m/s 以上になるか fix を失うと戻ります。戻し方の 1 行目は `Plane or boat moves (auto)` になります。波で揺れるボートの上では IMU が静止にならないので減光しません。
* **電池低下**: 3.5V 以下で 4 秒点灯・4 秒消灯、3.0V 以下で 2 秒点灯・10 秒消灯をくり返します（点灯中はいつもの明るさ。フッターに `SAVER` / `SAVER2`）。
* 値は `settings.h` の `TFT_BL_*` / `BL_AUTO_*` / `BL_ECO_*` / `BL_DIM_*`、動きは `backlight.cpp`。

### IMU / ESKF 画面（点検と較正）
2 ページ構成（短押し＝カーソル移動、長押し＝実行）。操作する項目はすべて 1 ページ目にあります。
* **1 ページ目（点検手順）**:
  1. `SET PITCH`: 機体の現在ピッチ申告値（-3.5〜+2.0°、0.5° 刻み）。本番プラットホーム（-3.5°）でも申告値に合わせれば正確に水平較正可能。
  2. `SET ROLL`: ロール申告値（通常 0°。ウィングロー保持時のみ使用）。
  3. `APPLY`: ゼロ点較正の実行。ボタンを離してから 1 秒後に実行（ボタン押下による機体揺れを回避）。
  4. `Roll/Pitch/Yaw func`: 姿勢機能の一括 ON/OFF マスタースイッチ。
  5. `Roll trim during flight`: 直進中のロール自動トリムの ON/OFF。
  6. `Wind estimate`: 風推定の ON/OFF。
* **2 ページ目（見るだけ）**: 上に生ジャイロ・加速度と静止判定、下に ESKF 内部診断・ヨー精度・`level offset`（前回 APPLY 日時）。行は `< Back to page 1` と `Exit >>`（地図画面へ）だけ。
* 右上のマークと、設定画面の `IMU / ESKF detail` 行のマークは同じ判定です（ESKF 収束・姿勢機能 ON・自動ロールトリム ON・トリム累積が小さいで緑の丸、要 APPLY で赤の ×）。ESKF が収束するまでは設定画面の行もオレンジの三角です。

---

## 警告音・警報

詳細は **[音仕様 (docs/pons_sound.md)](docs/pons_sound.md)** を参照してください。

* **航路・コース警報**: 15° 以上の針路変化で Chime＋「トラック」、向かうべき方位（TC）からのズレ放置で 4Chime＋「進路、右(左)に旋回」（修正中は停止。Auto 10km の往路・復路が飛行中に切り替わってから 3 分は音を出さず、画面の円弧・矢印だけ）。
* **バンク角警告**: ロール絶対値が 4° を 1 秒超えると「バンク！バンク！」音声。
* **待機中姿勢ズレ / 較正警告**: 地上静止中に申告値から 3° ズレが 60 秒継続で警告。日付を跨いだ場合は再較正を促す音声。
* **電源・安全警報**: 電池電圧 3.5V 未満で「バッテリー低下」＋バックライト点滅省電力。過放電（3.0V 未満）ラッチ時は次回 USB 接続時に完全充電禁止ロック。高温充電（45°C 超）時は抜去警告。

---

## 大会本番での使い方（Auto 10km モード）

1. 目的地を **PLATHOME**、Navigation Mode を **Auto 10km** に設定。
2. プラットホーム上で右上が緑の `READY` となり、「準備完了」が鳴ることを確認。
3. 発進時は自動で `10K AWAY`（往路）となり、プラットホームから離れる最短距離方角へ誘導。
4. プラットホームから 10.475km 離脱すると自動更新音が鳴り `10K INTO`（復路）へ自動反転。目視でパイロン旋回を終えるまではコース警報を無視し、旋回完了後に誘導線へ合流。
   切り替えから **3 分はコース警報の音（4Chime＋「進路、右(左)に旋回」）を鳴らさない**（画面の円弧・矢印・`Turn` の箱は出る。`AUTO10K_COURSE_MUTE_MS`）。
   3 分を過ぎてもずれたままなら鳴る（止めていた間に画面で出た警報から 30 秒は休むので、最初の音は 3 分〜3 分 30 秒ほど）。
5. 復路でプラットホームから 1.5km 以内に入ると再び `10K AWAY` に切り替わり、1km パイロン探索を支援。ここでも切り替えから 3 分はコース警報の音を鳴らさない。
* 音を止めるのは、動いている間（測位あり・対地 2 m/s 以上）に切り替わったときだけ。台の上・地上で切り替わったとき（保存していた `10K INTO` で起動してプラットホームで `10K AWAY` に戻ったときなど）は止めない。
* 折り返し状態は SD に保存されるため、飛行中に電源再起動が発生しても直前のモードに正確に復帰します。

---

## ハードウェア構成と自作ガイド

### 発注受付
> **2027 年 4 月末まで受注受付を休止しています。**

個人事業主として受注・製作を受け付けています（休止明けから）。
* **フル機能**（GNSS ナビ・バリオ・無線・姿勢推定すべて）：1 個 4 万円（SD カード・ケース込）
* **GNSS ナビ機能のみ**（バリオ・無線・姿勢推定なし）：1 個 2 万円（製造・材料費が安くなるため）
* 2 個以上ご注文の場合は相応に割引します。
* 価格・納期・送料は個別にご案内します。見積もりをご希望の方は masaochiguchi@gmail.com までお問い合わせください。
* 納品前に全数動作確認を行います。

### 使用部品 (v7.1)
* **マイコン**: RP2350B (QFN-80) ＋ 外付け FLASH 16MB（W25Q128）
* **センサー**: SAM-M10Q（GNSS）、MS5611（気圧）、Murata SCH16T-K01-10（外付けフレキ IMU、SPI1）、VEML7700（照度）
* **無線**: E220-900T22S(JP) ＋ TX915-FPC-4510 アンテナ（920MHz LoRa）
* **ディスプレイ / 電源**: 2.8 インチ 1000 ニト TFT、DTP603048(PHR) 860mAh、MCP73831 充電 IC

> 発注用 BOM・JLCPCB 発注手順・手実装手順の完全なガイドは **[docs/hardware.md](docs/hardware.md)** を参照してください。

---

## ソフトウェアのビルド

* 環境: Arduino IDE ＋ arduino-pico コア
* 対象ボード: **Generic RP2350** / Flash: **16MB (no FS)**
* 依存ライブラリ: `TFT_eSPI`（`User_Setup` を [TFT_eSPI/CopySetupFile_TFT_eSPI.h](TFT_eSPI/CopySetupFile_TFT_eSPI.h) に置換）、`SdFat`（**2.3.1 以上**。2.3.0 は RP2350 で起動時の SD 初期化に失敗する）
* 書き込み前確認: `settings.h` 冒頭の `RELEASE` を有効化し、`BUILDDATE` / `BUILDVERSION` を更新。

---

## SD カードの構成

```
/
├── settings.txt                  # 設定ファイル（装置が自動更新）
├── rtc_backup.txt                # GNSS の時計の電池（BT1）があと何時間もつかの推定（本体が 5 分ごとに書く。消してもよい）
├── gnss_dbd.bin                  # GNSS の航法データベースの写し（止まっているとき 30 分ごとに書く。BT1 が切れた起動で戻す。消してもよい）
├── mapdata.csv                   # 独自追加地図（KML 変換データ）
├── destinations.csv              # 追加目的地（名前, 緯度, 経度）
├── override_pilon_coordinate.csv # パイロン座標の上書き
├── data/                         # 自機の飛行ログ CSV（2Hz。姿勢・風・推定 IAS* の列も含む）
├── received/                     # PONS Link で受信した他機ログ CSV
├── imuraw/                       # 生 IMU バイナリログ（250Hz。2026-11-13 より前は 62.5Hz）
├── trash/                        # Re:PONS の「SD の整理」で移したログ（trash/<回>/<元のパス>。戻せる。空にするまで場所を取る）
└── log.txt                       # 起動・診断・通信イベントログ
```

* **SD の整理**（2026-11-25〜）: Re:PONS の「🧹 SD の整理」で、本体が書いた名前のログ（`data/`・`received/` の `YYYY-MM-DD_HHMM.csv`、
  `imuraw/*.bin`、`log.txt`）だけを**ゴミ箱（`trash/`）へ移す**・**戻す**・**ゴミ箱を空にする**。設定・地図・目的地・パイロン・DBD・BT1 の推定と、
  名前の形が違うファイル（過去大会のデータなど）は扱わない。移す・空にするには **PC 接続中の本体の画面に出る 4 桁の番号**と
  **本体のパスワード**（`settings.h` の `PONS_SD_WIPE_PASSWORD`。いまは `deletealllog`）が要る。戻すとき同じ名前があれば `_r<回>` を付ける（`log_r003.txt`）。
  SD の空き容量もファイルの一覧と整理の画面に出る。仕組みは [docs/pons_webserial_protocol.md](docs/pons_webserial_protocol.md) §4 (10)。

* **飛行 CSV フォーマット (`data/*.csv`)**: 2Hz 記録
  ```csv
  latitude,longitude,gs,TrueTrack,GNSS_Altitude,KF_Altitude,KF_Vspeed,pressure,voltage,numsat,date,time,lux,backlight,
  roll,pitch,yaw,pitch_avg,roll_trim,yaw_acc95,wind_mps,wind_dir,tas_mps,hdr,alpha_avg
  ```
  `tas_mps` は推定 IAS\*（35 °C 相当。大きい枠の設定にかかわらず書く。出せないときは空欄）、`hdr` は大きい枠に出していたもの
  （0 = 真方位、1 = 旧平均ピッチ、2 = 推定 IAS\*、3 = 上下限、4 = 地上、5 = 旧 V/S 札、6 = IAS\* 欠測、7 = 平均迎角）。`alpha_avg` は平均迎角 [度]。
  リプレイはこの 2 列で当時の画面を出す（いまの係数で計算し直さない）。受信ログ（`received/`）も同じ 2 列のあとに、
  機体の速度精度 `sacc_mps`（2026-11-20〜。電波で 8 発に 1 回届いた値。0.5 m/s 以上は 0.25 刻み、分からなければ空欄）。
* **目的地の追加 (`destinations.csv`)**: 
  SD カードのルート直下に配置。1 行に `名前,緯度,経度`（例: `KARASU30,34.637688,136.546832`。`#` の行は注記）を記述。
  内蔵 8 件（PLATHOME / N_PILON / S_PILON / TAKESHIMA と TF の場所 KASAOKA03 / KASAOKA21 / SHIRAHAMA34 / SHIRAHAMA16）の後ろに、
  合わせて 100 件まで足される。**内蔵や上の行と同じ名前（大文字・小文字は区別しない）の行は足さない**（log.txt に `DESTINATIONS: skip …`）。
  **Re:PONS の本体設定の「目的地（destinations.csv）」で見る・足す・消す・書き換えられる**（保存後に本体を再起動すると使われる）。
  機体・予備機・ボートの 3 台で同じにしないと、無線で目的地が合わない（受信機に無い目的地は「未選択」になる）。
* **パイロン座標上書き (`override_pilon_coordinate.csv`)**:
  大会直前に再ビルドなしでパイロン座標を上書き可能（`PLATHOME`, `N_PILON`, `S_PILON`, `PILON_1KM`, `TAKESHIMA`）。設定画面の `Map data detail >` で `COURSE SD OVERRIDE` と表示されていれば適用完了。
  1 行 1 地点で `NAME,緯度,経度`（`#` の行は注記）。**Re:PONS の本体設定の「コース（パイロン）」からも変えられる**（2026-11-23〜。保存後に本体を再起動すると使われる）。
* 設定画面の `Map data detail >` の最初の 2 ページは、内蔵地図の収録範囲の絵（2026-11-14〜）。1 ページ目は日本全体、2 ページ目は飛行エリアに寄せて番号付き。
  赤＝最大ズームで持っている範囲、橙＝その周りの中精細、青＝地域。短押しで一覧のページへ進む。
* **独自追加地図 (`mapdata.csv`)**:
  Google Earth の KML パスから `tools/kml_to_mapcsv.py` で生成。PATH 名の 1 文字目で線の色を指定可能（`r`=赤 / `o`=橙 / `g`=灰 / `m`=マゼンタ / `c`=シアン / `b`=青）。
* **GNSS の受信状態（`log.txt` の `grf` 行。60 秒ごと）**:
  ```
  120:grf n=60 jam50=0 jmax=12 agc=3300(2976-3534) noise=82 cno=31.8/19.5 trk=12.3 used=8.1 fix=100%
  ```
  `n` は 1 分に届いた MON-RF の数（60 前後。大きく少なければ GNSS が止まっていた）、`jam50` は jamInd（狭帯域の妨害の強さ）が
  50 以上だった数、`jmax` はその最大、`agc` は AGC の平均（最小-最大）、`noise` は雑音、`cno` は C/N0 の上位 4 / 全体 [dB-Hz]、
  `trk` は追尾していた衛星・`used` は測位に使っていた衛星の平均、`fix` は Fix していた割合。値は自機の GNSS（ミラー中も）。
  形を変えたら Re:PONS の log.txt の表示も合わせる（CLAUDE.md）。
  1 秒ごとの生の行（`GRF:`）が要るときは settings.h の `GNSS_RF_LOG_RAW` を 1 にする。

---

## ツール (tools/)

* **[Re:PONS](tools/repons/index.html)**（リ・ポンズ。旧名 Flight Viewer）: ブラウザ（Chrome / Edge）完結型の WebSerial ログ吸い出し・可視化再生ツール。
  * 風の三角形（Wind Triangle）、人工水平儀・スリップボール、横滑り角推定（$\text{Est.}\beta$）HUD、自機／受信機（ボート）の連携プロットに対応。
  * **SD の整理**（2026-11-25〜）: 「🧹 SD の整理」。ログをゴミ箱へ移す・戻す・ゴミ箱を空にする、SD の空き容量。移す・空にするは
    本体の画面の番号とパスワードと確認のあとで本体がする（照合と直前の数え直しは本体）。`sd_wipe.js`。
  * **目的地の一覧の編集**: 「本体設定」の「目的地（destinations.csv）」で、SD の destinations.csv を
    見る・足す・消す・並べ替える・座標を直す。内蔵の 8 件は見るだけ。保存は「変更内容を確認して保存」で、反映は本体の次の起動から。`dest_editor.js`。
  * **SD の log.txt も見られる**（2026-11-11〜）。PC 接続の一覧から開くか、手元の log.txt を開く・ドロップする。起動ごとに分けて
    日時・版・最初の測位・エラーと警告の数を並べ、毎分の行（電池・GNSS の受信・CPU 温度・IMU・BT1・充電）をグラフにし、
    行を種類と重さで色分けして検索・絞り込みできる。log.txt は消されずに伸び続けるので、1MB を超えたらふだんは最新の 1MB だけ取る
    （`PONS:GETTAIL`。「全部」も選べる）。プロトコルは [docs/pons_webserial_protocol.md](docs/pons_webserial_protocol.md)。
  * ファイル: `index.html`（画面と版数）・`repons.css`・`player.js`（再生・地図・CSV）・`gauges.js`（計器・グラフ）・
    `serial.js`（PONS との接続）・`logview.js`（log.txt）・`settings_editor.js`（本体設定）・`hooks.js`・`analysis_*.js`・
    `olddata_open.js`・`video_sync.js`・`live_launcher.js`。CSS と JS は index.html が版数付きでこの順に読む（2026-11-23 に index.html を分けた）。
  * **ライブ配信**（2026-11-23〜・実機確認済み）: ヘッダーの「📡 ライブ」で別窓（`live.html`）を開き、USB でつないだ**受信機**から
    `PONS:LIVE,ON` で受けた行で**機体の画面を本体と同じ見た目で描き直す**（本体と同じ hires のベクター地図・送信機の縮尺。届いたらすぐ描く）。
    画面の下にボートの受信強度と機体までの距離の帯。OBS でこの窓を取り込んで配信する。受けた行は保存・再生できる（受信機が無くても練習できる。
    模擬の記録は `test/make_live_sample.py`）。**「🎬 デモ」**（2026-11-29〜）は作り物の飛行（台の上 → 離陸 → 北パイロンの方へ 10.5 km で折り返し → 復路で着水。約 48 分。
    受信の途切れ・コース警告つき）を受信機から届くのと同じ行で流す（`live_demo.js`。場面を選んで途中から・`live.html?demo=cruise` でも始まる。帯は LIVE の所が DEMO）。窓の中身は `live.js`（接続・行の読み取り・帯）・`live_screen.js`（本体の地図画面の写し）・`live_tft.js`（TFT_eSPI の写し）・
    `live_map.js`（地図）・`live_assets.js`（本体の文字）。設計は [docs/pons_live_stream_plan.md](docs/pons_live_stream_plan.md)、行の形は docs/pons_webserial_protocol.md §4 (9)。
    **「📈 グラフの窓」**（2026-12-02〜）は別の窓（`live_graph.html` / `live_graph.js`）に G/S・IAS\* と平均 α・平均 P・γ（＝平均 P − 平均 α）の直近 30 秒を
    流れるグラフで描く（既定で開く。値はライブの窓の `live_graph_link.js` が渡し、グラフの窓は USB を開かない。背景を緑にすれば OBS のクロマキーで抜ける。設計書 §10.8）。
    **「📺 配信の窓」**（2026-12-03〜）: ライブの窓は「操作の窓」（パネルを出したまま）で、OBS は画面と帯だけの配信の窓（`live_display.html` / `live_display.js`。
    live.js を配信の窓の役で読み、操作の窓から `live_display_link.js` が渡す行を同じ道で描く。USB を開かない）とグラフの窓を取り込む（設計書 §10.9）。
    **「📥 アプリとして入れる」**（2026-12-07〜）: Chrome・Edge（Windows・Mac）で https の Re:PONS から開くと、ライブをアプリとして入れられる（`live.webmanifest`・`live_install.js`）。ただし配信の窓が小さく開き、結局 OBS でクロップが要るので**推奨しない**（2026-12-07。設計書 §10.10）。
    地図 `vectormap_hires.js`（gzip 4.7MB を base64 にした .js。file:// で開いても読める。OpenStreetMap 由来・ODbL）は `tools/vectormap/build_vectormap.py --variant hires` が `export_repons_map.py` で作り直す。
* **解析スクリプト**:
  * `tools/logcsv2kml4earth.py` / `logcsv2tourkmz.py`: Google Earth 用 KML / KMZ 変換
  * `tools/createmovie_csv2mp4.py`: 飛行再現 MP4 動画生成
  * `tools/flightanalysis/`: スペクトル解析、フゴイド周期・過負荷 G 評価。`tas_gamma_check.py` は推定 IAS\* と上昇・降下（経路角 γ）の分析
    （[docs/pons_tas_gamma_plan.md](docs/pons_tas_gamma_plan.md) の数字の出どころ。大会ログの平文が要る）
  * `tools/olddata/`: 2024〜2026 年の大会ログ（Re:PONS で開ける形。**公開の許可が無いので暗号化**。
    `python3 tools/olddata_crypt.py decrypt` で戻す。パスワードはチームの担当者に聞く。→ [tools/olddata/README.md](tools/olddata/README.md)）
  * `tools/imulog/`: SD の生 IMU ログ（`imuraw/*.bin`）の解析。`decode_imulog.py`（読み出し）、`eskf.py`（機上の姿勢 ESKF の PC 版）、
    `vario.py`（機上のバリオ KF の PC 版。V/S を再現し、`--flight-csv` で機上の CSV の V/S と比べる。2026-11-11〜）、`merge_flight.py`（飛行 CSV との結合）、
    `cadence.py`（前後の加速度の振動からパイロットのケイデンスを推定する。目安は踏み込み 180 回/分＝3.0Hz。2026-11-18〜、人力機では未確認）など
* **アセット・ファーム生成**:
  * `tools/vectormap/build_vectormap.py`: OpenStreetMap から内蔵ベクタ地図データを生成
  * `tools/gen_wav_flash.py`: 音声 WAV を FLASH 焼き込み用 C++ データへ変換
  * `tools/gen_guide_flash.py`: 案内画像（IMU/ESKF 画面の入口 `tools/imu_guide/*.svg`、推定 IAS\* `tools/tas_guide/*.svg`）を FLASH 焼き込み用 C++ データへ変換（`--render` で SVG を Chrome で等倍の PNG にする。`--check` で一致を検査）
* **単体テスト・検証**:
  * `tools/check_release.py`: リリース前設定・FLASH アセット CRC・全ホスト単体テストの一括検査スクリプト
  * `tools/attitude_test/`: PC 上での 250Hz ESKF アルゴリズム検証スイート
  * `tools/wire2_test/`: PONS Link Wire2（32B フレーム・8 回転枠・ビーコン）単体テスト
  * `tools/vario_test/`: バリオ 3 状態 KF・鉛直加速度ガード・MS5611 復帰 reinit 単体テスト
  * `tools/dbd_test/`: GNSS 航法データベース（MGA-DBD）保存・復元・時刻注入単体テスト
  * `tools/sch16t_test/`: Pico 2 を用いた SCH16T-K01 単独 SPI テスト用スケッチ

---

## 着水（水没）後の処置

1. 電源を即座に OFF にし、外装ケースを開けて水分を完全に拭き取る。
2. バッテリー端子および TFT フレキを取り外し、基板を無水エタノールで洗浄。
3. シリカゲルを入れた密封袋で数日間徹底乾燥（湿度 20% 以下推奨）。
4. GNSS バックアップ電池（MS621FE）およびスライドスイッチは腐食しやすいため点検・交換を推奨。

---

## English summary

**PONS (Pilot Oriented Navigation System)** is an open-source GPS/GNSS navigation display for pilots of
human-powered aircraft (HPA), built for the Japan International Birdman Rally at Lake Biwa, Japan.
The board design (KiCad), the firmware (Arduino on RP2350) and the analysis tools are all in this repository.
Most of the documentation is in Japanese.

* **Flight record**: used by the Osaka University "albatross" team on the chase boat (2024–2026) and on board
  the aircraft (2025, 2026). The team won the 2025 rally. v3–v6 are flight-proven;
  this branch (v7.1, for the 2027–2028 rallies) has not flown yet.
* **Voice guidance**: the pilot does not need to watch the screen. Course-deviation and track-change alerts
  and a bank-angle warning are spoken (in Japanese).
* **Auto 10 km mode**: switches from outbound to inbound guidance at the 10 km turnaround by itself.
* **Attitude estimation (ESKF)**: fuses a Murata SCH16T-K01 IMU with GNSS track and ground speed. No magnetometer.
* **Wind and estimated airspeed (IAS\*, the IAS at 35 °C)** without an airspeed sensor, from the averaged pitch angle and GNSS ground speed.
* **Variometer**: a Kalman filter fusing vertical acceleration and an MS5611 barometer.
* **PONS Link**: 920 MHz LoRa telemetry (E220-900T22S(JP)) that mirrors the pilot's screen on the chase boat.
  350 m measured range.
* **Hardware**: RP2350B, u-blox SAM-M10Q, 2.8-inch 1000-nit TFT, built-in OpenStreetMap vector map,
  microSD logging at 2 Hz. 59 × 81 × 20 mm, about 62 g with the case.
* **Tools**: a browser-based log viewer, Re:PONS (WebSerial), Google Earth KML export and flight analysis scripts
  (phugoid period, load factor).

Contact: masaochiguchi@gmail.com (X: masao_mobile)

---

## 開発者向け

* 問い合わせ：開発者 大阪大学 albatross OB 7 期 MasaoC（masaochiguchi@gmail.com / LINE, X: masao_mobile）

## ライセンス

* **ソースコード本体** (`*.ino`, `*.cpp`, `*.h`, `tools/*.py`): [MIT License](LICENSE)
* **内蔵ベクタ地図データ** (`vectormap_data.cpp`): [Open Database License (ODbL) v1.0](LICENSE.ODbL)  
  *Map data © OpenStreetMap contributors*
