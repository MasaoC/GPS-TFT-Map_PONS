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
  姿勢センサーを Murata SCH16T-K01（外付け FPC）とし、電源回路の安全対策（Q3/Q4/F1/U10）を施した最新設計です（BNO085 搭載の初代 v7 基板は廃止）。
* **v3〜v6 ブランチが実際にフライト利用した実績のある安定版です。** v7.1 はまだ大会で使っていません。

ファームウェア **1.25**（2026-12-29）。PONS Link の無線形式は `0xC8` で、送受信機は同じ形式のファームで使ってください（1.20 までの `0xC4` とは通じません）。

**大会・試験飛行の当日はこちら → [出発前の READY 確認](#ready-になる条件)**

### 目次
* [PONS を導入するメリット](#pons-を導入するメリット) ・ [ドキュメント一覧](#ドキュメント一覧) ・ [スペック](#スペック-v71)
* [設計と根拠](#設計と根拠): [姿勢推定（ESKF）](#1-姿勢推定eskf-誤差状態カルマンフィルター) ・ [推定 IAS\* と風](#2-推定-ias-と風の推定) ・
  [GNSS の起動](#3-gnss-の起動を速くするassistnow-autonomous) ・ [PONS Link](#4-pons-link機体ボート-テレメトリ無線) ・
  [対地速度の門](#5-対地速度で切り替わるもの開発者向けの一覧)
* [画面仕様と操作](#画面仕様と操作) ・ [警告音・警報](#警告音警報) ・ [大会本番（Auto 10km）](#大会本番での使い方auto-10km-モード)
* [ハードウェア](#ハードウェア構成と自作ガイド) ・ [ビルド](#ソフトウェアのビルド) ・ [SD カード](#sd-カードの構成) ・ [ツール](#ツール-tools) ・
  [着水後の処置](#着水水没後の処置) ・ [既知の動き](#既知の動き直していないもの) ・ [English summary](#english-summary) ・ [ライセンス](#ライセンス)

---

## PONS を導入するメリット

**飛んでいる間の「道具」であり、飛んだあとの「計測器」でもあります。** 当日の誘導と、次期機体の設計の両方に活用できます。

### 鳥人間コンテストに特化している点
* **パイロット中心設計**: 直射日光下（1000 ニト高輝度 TFT）や騒音・ペダリング負荷のなかでも、画面を注視せず音声警報だけでコースやバンク角を把握できる。
* **Auto 10km 自動誘導**: プラットホーム離脱から 10km 折り返し、帰還までを距離で自動判定して案内（→ [大会本番での使い方](#大会本番での使い方auto-10km-モード)）。
* **機上風向・風速推定**: 対気速度センサーなしで、ピッチ角と対地速度から風向・風速をリアルタイム推定（→ [風の推定](#24-風の推定)）。
* **PONS Link（機体⇄ボート テレメトリ）**: 920MHz 帯 LoRa で、ボートの受信機に機体の航法画面・風・警報音をミラー（→ [PONS Link](#4-pons-link機体ボート-テレメトリ無線)）。

### 次期機体の設計へのフィードバック
SD カードのログを付属ツール（`tools/`）で解析し、機体特性を定量評価できます。
* **縦の癖**: フゴイド周期の同定、対気速度の分散推定、巡航余裕度の確認。
* **横の癖**: 上反角・ラダー効果に起因するロール／ヨーの固有周期分析。
* **構造荷重の検証**: 巡航中の鉛直加速度（実測最大 +0.18 / −0.25 G、荷重倍数 1.17 / 0.77）から主桁設計荷重を裏付け。

---

## ドキュメント一覧

| ドキュメント | 対象・内容 |
|---|---|
| **[docs 案内](docs/README.md)** | 開発・製作・機能仕様・設計メモ・TODO の一覧 |
| **[PONS_HPA v7.1 説明書](https://docs.google.com/document/d/1KvTG9RTmQfcqMZj5Lb0X9cOWW-vuLJjpPzH3PTkBcsk/)** | **パイロット・ボートマン向け**。操作手順、画面の見方、警告音の意味、大会当日の運用手順（Google Docs） |
| **この README** | **開発者・自作者向け**。設計根拠（数式・アルゴリズム・電波）、ハードウェア構成、SD 構成、解析ツール |

---

## スペック (v7.1)

| 項目 | 仕様 |
|---|---|
| **外形寸法 / 重量** | W59 × H81 × D20 mm / 約 62g（ケース込） |
| **ディスプレイ** | 2.8 インチ **1000 ニト** 高輝度 TFT（Newhaven NHD-2.8-240320AF-CSXP-F）。自動調光対応 |
| **GNSS** | u-blox SAM-M10Q（位置の表示・記録は 2Hz、姿勢推定には 4Hz の速度を使う、位置精度 1.5m、AssistNow Autonomous 対応、ファーム ROM SPG 5.10） |
| **気圧センサー** | MS5611（約 40Hz 計測・約 4Hz でバリオ KF へ融合、2Hz SD 記録） |
| **モーションセンサー** | Murata **SCH16T-K01-10**（外付けフレキ、SPI1 250Hz ポーリング） |
| **姿勢推定** | **機上 250Hz ESKF**（GNSS 航跡ヨー注入 ＋ 2Hz 重力観測レベリング） |
| **昇降計（バリオ）** | **KF 融合**（SCH16T 鉛直加速度 ＋ MS5611 気圧高度。デッドバンド ±0.20m/s） |
| **無線 (PONS Link)** | 920MHz LoRa（E220-900T22S(JP)、技適取得済・免許不要、送信 13dBm / 実機の実用限界 **約 150m**（モジュール単独・雑音の少ない所で最大 350m）） |
| **バッテリー / 電源** | LiPo 860mAh、USB-C 充電（303mA）。電源スイッチ後段ロードスイッチ Q3、逆接保護 Q4、過電圧保護 U10 |
| **稼働時間** | 輝度 High で約 2.3 時間。Low は昼の屋外で約 3.7 時間・夜や室内で約 7.5 時間（ログからの推定。満充電から空までの通しの試験はまだ） |
| **ストレージ** | 内蔵 16MB FLASH（W25Q128：ベクタ地図・音声 44 ファイル・起動ロゴ）、microSD（ログ記録） |

---

## 設計と根拠

### 1. 姿勢推定（ESKF: 誤差状態カルマンフィルター）
内蔵フュージョンチップ（BNO085 等）は協調旋回で比力の横成分がゼロになるためロール角を過小評価し、地磁気方位も機体の電子機器で 30° 以上狂います。
PONS は **生のジャイロ・加速度（SCH16T）** と **GNSS の航跡・対地速度** を機上の ESKF で融合します。磁気センサーは使いません。

* **初期水平化**: 静止 2 秒の平均比力から初期ロール・ピッチを決める。
* **初期ヨー（`YAW ALIGN`）**: 向きは動き出すまで決まらず（その間は黄色の `YAW ALIGN`）、決まるまで GNSS 速度は ESKF に入れない
  （大きく外れたヨーのまま入れると、残差をロール・ピッチのせいにして壊す）。
  発進加速で IMU の水平加速度と GNSS 速度の変化を回転 1 つで合わせ（2D 相関。対地 2 m/s 以上が 1 秒）、外れたら 3 m/s 以上で航跡を入れる
  （2〜3 m/s で航跡に戻さないのは、人が機体を持って横向き・後ろ向きに運ぶ間に 90°・180° ずれた向きで決めないため）。
  「速度の向き＝機首」を仮定しないので横滑り・風・取り付けのずれに左右されない。自転車・車の実データで誤差 RMS 3.2°（飛行では未確認）。
  決まったヨーは止まっても下ろさない。**発進の前に 7 秒ほど止めて置く**とジャイロのゼロ点を覚え、確定後の σ が育たない。
  → [docs/pons_yaw_init_plan.md](docs/pons_yaw_init_plan.md)
* **重力観測（レベリング）**: 準定常直進時（旋回レート小、$\Vert a\Vert \approx 1g$）に比力の水平成分を 2Hz で観測し、GNSS が途絶えてもロール・ピッチの
  長期ドリフトを防ぐ（実機走行試験で誤差中央値 21.3° → 1.3°）。

### 2. 推定 IAS\* と風の推定
対気速度センサーを使わず、平均ピッチと V/S から対気速度を推定し、対地速度との差から風を推定します。
仕組みと精度は **[docs/pons_tas.md](docs/pons_tas.md)**、経路角 γ の補正の根拠は [docs/pons_tas_gamma_plan.md](docs/pons_tas_gamma_plan.md)。

#### 2.1 式
定常飛行の揚力の釣り合い $L = W = \frac{1}{2}\rho V^2 S C_L$ と、揚力係数を迎角の一次式とみなす近似から求めます。

$$V(\alpha) = V_0 \sqrt{\frac{m}{93.8\,\mathrm{kg}}\,\frac{K}{K + \alpha}},\qquad \alpha = \bar\theta - \bar\gamma,\qquad \bar\gamma = \arctan\frac{\overline{V/S}}{V}$$

* $\alpha$: 平均迎角 $\bar\alpha$（機体の迎角）。主翼の迎角ではありません（主翼は取付角の分だけ大きく、取付角は $K$ に入っています）。
* $\bar\theta$: 過去 10 秒の平均ピッチ（機体の基準線が水平で 0。SET PITCH で合わせる）。$\overline{V/S}$: 同じ窓の V/S（気圧と鉛直加速度の KF）の平均。
* $\bar\gamma$: 上昇・降下の経路角。上昇中のピッチには γ が含まれるので、引かないと上下動が速度の変化に見えます。
  γ は補正前の $V(\bar\theta)$ でいったん出し、補正後の速度で 1 回出し直します。
* $m$: 飛行時総重量。$V_0$: 設計総重量 93.8 kg・ピッチ 0° での巡航速度。
  $K$: θ=0 の姿勢から揚力ゼロの姿勢までの角度（取付角 − 零揚力角。揚力係数ではない）。比を取ると揚力傾斜は消えるので、式に残る角度は $K$ だけです。
* 結果は `airspeed_min`〜`airspeed_max` で頭打ち（張り付いたら灰色の箱）。V/S の窓が欠けている間は IAS\* も風も出しません（灰色の `--`）。
* **増減はよく当たり、値そのものは係数しだい**です（2025 年の対気速度センサー付きログでは、係数を当てはめれば RMS 0.14 m/s）。
  ずれの元は係数（$V_0$・$K$）、取り付けと SET PITCH（**1° で約 0.4 m/s**）、総重量の入力（5 % 重いと約 +0.17 m/s）。

#### 2.2 係数（`settings.txt`）
係数は機体・重量・重心で変わるため、SD カードの `settings.txt` で設定します（ファームの書き替えは不要）。

| キー | 意味 | 既定値 | 設定範囲 |
|---|---|---|---|
| `airspeed_v0` | $V_0$: 設計総重量のピッチ 0 度での巡航対気速度 [m/s] | 7.07 | 3〜20 |
| `airspeed_k` | $K$: θ=0 の姿勢から揚力ゼロの姿勢までの角度（取付角 − 零揚力角）[度] | 10.00 | 3〜60 |
| `airspeed_weight_kg` | 機体・パイロット・装備を含む飛行時総重量 [kg] | 93.80 | 50〜150 |
| `airspeed_min` | 推定対気速度の下限 [m/s] | 5.80 | 1〜20 |
| `airspeed_max` | 推定対気速度の上限 [m/s] | 9.90 | 1〜25 |

* Re:PONS の「本体設定 → 推定 IAS\*・風」で総重量を入力すると、重量補正が曲線に反映されます。
* `airspeed_min` ≥ `airspeed_max` のときは両方を既定に戻し、log.txt に `ERR airspeed_min ...`。起動時に読んだ値は log.txt の `AIRSPEED MODEL` 行。

#### 2.3 IAS\* と TAS の違い（気温・気圧）
画面の名前は **`IAS*`（\* = 30 °C 相当）** です。既定の $V_0$・$K$ は 30 °C・1013 hPa の空気密度（約 1.164 kg/m³）で決めたので、推定値は TAS ではなく
「30 °C の空気だったときの速さ」＝ IAS に比例する値です（一般的な IAS の約 1.026 倍）。気温が低いほど空気が重く、実際の TAS は遅くなります
（TAS ＝ IAS\* × √((気温 + 273.15) / 303.15)。1013 hPa のとき）。

| 気温 | 空気密度 [kg/m³] | 実際の TAS（IAS\* との差） | IAS\* 7.10 m/s のときの TAS |
|---|---|---|---|
| 35 °C | 1.146 | +0.8 % | 7.16 m/s |
| 30 °C | 1.164 | 0 % | 7.10 m/s |
| 25 °C | 1.184 | −0.8 % | 7.04 m/s |
| 15 °C | 1.225 | −2.5 % | 6.92 m/s |
| 5 °C | 1.269 | −4.2 % | 6.80 m/s |

* 画面の IAS\* と平均迎角は気温・気圧で換算しません（失速やトリムの目安は IAS なので）。**風の推定だけ** TAS に直して使います（2.4）。
  経路角 γ も IAS\* で割るのでずれますが、V/S 0.5 m/s でも約 0.05 m/s。気圧は 10 hPa で約 0.5 % 効きます。
* コードの名前は `ias`（ias.cpp・`attitude_get_ias()`・`HDR_IAS_*` など）。CSV の列 `tas_mps`・設定のキー `header_tas`・音声と案内画像のファイル名は
  古いログと SD の設定を読めるよう tas のまま（[docs/pons_tas.md](docs/pons_tas.md) §1.1）。

#### 2.4 風の推定

$$\vec W = \vec V_{\mathrm{GS}} - \vec V_{\mathrm{air}},\qquad \vec V_{\mathrm{air}} = \mathrm{TAS}\,(\sin\psi,\ \cos\psi)\quad(\text{東},\ \text{北})$$

$$\mathrm{TAS} = \mathrm{IAS}^* \sqrt{\frac{T + 273.15}{303.15} \cdot \frac{1013.25}{p}}$$

* 対気速度の向きは ESKF の機首方位 ψ（横滑り角 β = 0 とみなす）。β があると風の誤差は「対気速度 × sin β」（β を入れるかは [TODO](docs/pons_todo.md) §5）。
* 旋回中の横滑りを混ぜないよう、**直進中（対地 2 m/s 超）だけ**時定数 10 秒で更新し、直進が累計 10 秒たまってから表示。対地 1 m/s 以下で捨て、ヨーの精度が悪い間も出さない。
* **気温 T は表と時刻だけで決める**: 彦根の月別平年値（気象庁 1991〜2020 年の日最高・日最低）を日付で補間し、日最低を 5 時・日最高を 15 時（JST）に置いた
  余弦の曲線で時刻の分を出す。温度センサー・本体での入力・起動時の温度は使わない（基板は外気より 10 °C 以上高く、入力は古いまま残り、起動時は保管場所に左右される）。
* **気圧 p は MS5611 の値**（ケースの中でも正しく測れる。読めない・850〜1100 hPa の外なら 1003 hPa＝標準大気で湖面 85 m）。係数は 1 分ごとに出し直し、GNSS の時刻が無い間は 1.0。
  使った値は log.txt の `AIR TEMP` 行（時刻が分かった最初と 1 時間ごと）。
* 当日の気温が平年と ±4 °C 違うと風は約 ±0.05 m/s ずれる。補正が効くのは寒い時期（晴れた冬の 5 °C・1030 hPa で約 0.4 m/s → 0）。
  → [docs/pons_wind_airtemp_plan.md](docs/pons_wind_airtemp_plan.md)

#### 2.5 表示
* ヘッダー右の大きい枠の既定は **推定 IAS\***（青い箱に白字。`header_tas:0` で平均迎角 ᾱ）。地上は白い横線と `GROUND` の札で、対地 2 m/s 以上が 10 秒続くと取れる。
  1 m/s 未満が 5 秒続くと線が戻る。数字の左の `~` は推定の印。地図の上端の右に平均バー付きの小箱 `IAS*`、平均ピッチ `P̄` は瞬間ピッチ `P` のすぐ上。
  線と札は 1 組だけで、強い順に `CALIBRATE`（赤。較正のやり直しが要る）・`NO GNSS`（橙。GNSS の速度が来ていない）・
  `YAW ALIGN`（黄。向きがまだ決まっていない。2〜3 m/s 以上で動けば決まる）・`GROUND` / `WAIT 10s`（白）。平均ピッチの箱にも同じ札（地上の白は除く）。
  灰色の箱は上下限に張り付いたとき（数字）と V/S の欠測・復帰待ち（`--`）。
* IAS\* の案内の曲線（IMU/ESKF 画面の `IAS* curve >`）は横軸が平均迎角 `ᾱ`。いまの係数で描くので `settings.txt` の値の確認にも使える。
  → [docs/pons_tas.md](docs/pons_tas.md) §4

#### 2.6 車で確かめるとき
車には迎角が無いので、確かめられるのは γ の補正（坂で平均ピッチ ≈ γ になって打ち消し合うか）だけです。γ は IAS\*（車では 7 m/s 前後）で割るので、
**車が IAS\* より速いと γ を大きく見積もり**、上り坂で IAS\* が速く、下り坂で遅く振れます（14 m/s で走ると γ は約 2 倍）。坂では 25 km/h 前後で走ります。

### 3. GNSS の起動を速くする（AssistNow Autonomous）
GNSS の時計と軌道データ（エフェメリス）をバックアップ電池（BT1、MS621FE）で保つので、最後の測位から約 4 時間以内なら**起動から数秒で測位**します（ホットスタート）。
それより後でも、SAM-M10Q が自律予測した数日先までの軌道（AssistNow Autonomous。ANA）を BT1 で保つので、約 3 日以内なら多くは速く測位します
（データシートは 2 日前のデータで 4 秒。通常のコールドは 23 秒〜、小さいアンテナや悪い空では数分）。それより後は、時計が残っていても暦を読み直すのでコールドに近い。
ANA は BT1 が切れていた起動でも有効のまま（`GNSS_ANA_OFF_ON_COLD` = 0。切ると SD のデータベースの予測軌道が使われない）。

- **BT1 の充電**: 本体の 3.3V から D5 を通して充電（電圧を測る線は無いので残りは推定）。
  - **v7.1**: 電源が入っている間だけ（USB なら SW OFF でも本体が起動するので充電される）。
  - **v7.2**（`PONS_MAINBOARD_REV` = 72。実機未確認）: 電源を切っていても、主電池が約 3.92V を超えている間は主電池から BT1 を充電し、約 3.83V で止める（U6 MIC841・U7 RT9078・D9）。

  空の BT1 から充電した時間ともつ時間の目安（Seiko の充電カーブと u-blox のバックアップ電流 28µA からの見積もり）:

  | 充電した時間 | 10 分 | 30 分 | 1 時間 | 3 時間 | 6 時間 | 12 時間 | 満充電 |
  |---|---|---|---|---|---|---|---|
  | もつ時間 | 約 2 時間 | 約 5 時間 | 約 10 時間 | 約 1 日 | 約 2 日 | 約 3.5 日 | 約 8 日 |

  1 日 2 時間以下しか電源を入れないと、v7.1 では BT1 が毎晩切れる。**前の晩に USB で充電しておけば**翌朝まで十分もつ。
  本体はこの表に合わせて BT1 の残りを推定し（`rtc_backup.cpp`。SD の `rtc_backup.txt`）、充電ポップアップの `Fast GPS if OFF < …` に
  「いま切っても速く測位できる期間」（BT1 がもつ時間と、最後の測位から 3 日の短いほう）を出す。
- **SD の航法データベース**: 止まっている間に GNSS の航法データベース（UBX-MGA-DBD）を SD の `gnss_dbd.bin` へ写し、時計が死んでいた起動のときだけ戻す
  （`gnss_dbd.cpp`。保存から約 3 日以内なら効く見込み）。`log.txt` の `GNSS FIXED ... after boot rtc=lost dbd=40/52 resend=52/52 time=14.2s` に結果が出る。
- **外から時刻を入れる**: 時刻を知らない GNSS は戻したデータベースの一部を断るので、PC の時刻（Re:PONS）か無線の仲間の時刻を精度つきで入れる
  （`gnss_dbd_give_time()` 1 か所に集約）。
- **衛星系**: 起動時に CFG-SIGNAL を読んで `log.txt` の `GNSS SIGNAL ...` に残す。BeiDou は工場出荷の B1C のまま（B1I は GLONASS と同時に使えない）。
  衛星ごとの状態は `GNSS QZSS (...)` の行。
- **机の上の試験**: USB シリアルの `PONS:DBD,COLD` / `COLDONLY` / `HOT` / `SAVE` / `STATUS`、`COLD,TIME` / `COLDONLY,TIME`
  （[docs/pons_webserial_protocol.md](docs/pons_webserial_protocol.md)）。
- GNSS DETAIL 3 の下の 2 行は受け方の指標: `RF jam:12 50+:3/60 noise:91 agc:4464`（`50+` は直近 60 秒で jamInd が 50 以上だった秒数。6 以上で橙、18 以上で赤）と
  `C/N0 top4:30.8 mean:24.7 trk:14`。`log.txt` の `grf` 行と同じ物差し。

計画と根拠は [docs/pons_ttff_assist_plan.md](docs/pons_ttff_assist_plan.md)。

### 4. PONS Link（機体⇄ボート テレメトリ無線）
* 送信機（機体）から受信機（ボート）へ **32 バイト固定フレーム**（印 `0xC8`、回転枠は 4 バイト）を送る（テレメトリは下り一方向）。
  グループは A〜D（`settings.txt` の `link_group:B`）。推定 IAS\*・平均迎角・平均ピッチは毎回、風・ヨー精度・ヘッダー設定・状態 3 項目は 4 フレームに 1 回。
* 電波法に合わせ、標準はローワーバンド（CH0/3/6/9/12、SF8、1Hz）。混雑時はアッパーバンド（CH15/21/27）へ退避できる。
* **GNSS の時刻の助け合い**: BT1 が切れて時刻を知らない機体・ボートへ、時刻を持つ仲間が精度つきで時刻を渡す（印 `0x58` の 32 バイトのビーコン）。
  機体は時刻をもらう間だけ送信の合間も受信し、受信機の WIRELESS 画面に ` TIME?` と出る。機体が上りで変えるのは「GNSS へ時刻を 1 回入れる」ことだけ。
  `settings.txt` の `link_assist:OFF` で止められる（既定 ON）。
* **電波**: 受信の限界は琵琶湖畔の環境雑音（実測 −104 dBm）＋所要 SNR で約 −113 dBm。ふだんは SF8（延ばすときも SF10 まで）。
  アンテナは機体・ボートとも**垂直**に、ボートの受信機は湖面の反射を避けて**できるだけ高く**。→ [docs/pons_link.md](docs/pons_link.md) §8

### 5. 対地速度で切り替わるもの（開発者向けの一覧）
対地速度の門（飛んでいる 2 m/s・地上へ戻す 1 m/s など）と定数の一覧は [docs/pons_speed_gates.md](docs/pons_speed_gates.md)。門を足す・変えるときはそちらも直してください。

---

## 画面仕様と操作

### 画面各部の構成
* **画面上部**: 対地速度 (m/s)、推定 IAS\*（設定で平均迎角 `ᾱ` に切替）、真方位（`TT`）、速度精度（`sAcc`）。
  対地速度と真方位は、GNSS が断線・fix なし・衛星 0 のとき赤い横線で消し `NO GNSS` の札（受信モードでは送信機の断線と fix で判断）。
* **画面中央**: 内蔵ベクタ地図（OSM 由来）、現在位置、航跡（緑線、最大 500 点 / 約 25km。300m 以上の跳躍は線を引かない）、パイロン基準線、
  コース警報アーク（向かうべき方位への赤い円弧）、旋回指示矢印（コースずれ 15° 以上で点滅）。
* **画面右上**: 無線（PONS Link）の強度・役割アイコンと `CH-SF-Group`（無線 ON のとき）。
* **自機アイコンの下（中央）**: ESKF のヨー 3 桁と、その真下にヨー精度（`Y95`）。
* **画面左下**: 平均ピッチ（`P̄`）、瞬時ピッチ（`P`）、ロール（`R`）、自動ロールトリム（`Rtrim`）。
* **画面右下**: 風速（`W`）と風の矢印（吹いていく方向、色は風速）、風向 3 桁（吹いてくる真方位）。TRACKUP では風速を矢印の上、NORTHUP では下に置く。
* **画面下部**: JST 時刻、最大対地速度（MAX GS。2 回連続の小さい方）、目的地コース（TC）、目的地直線距離（km）、衛星数（15 以上で緑、14 以下は橙、4 以下は赤地、
  0 は点滅、分からないときは灰色の `--`）、バッテリー残量（充電中 `CHG`、SW OFF 充電 `SW OFF`、無線ミラー中 `s72r85`）。
* **画面最下部**: ナビゲーションモード（`10K AWAY` / `10K INTO` / `FLY INTO` / `FLY AWAY`）、目的地名、SD 認識状態。

### 設定画面
NAV 画面でスイッチ長押しで入ります。
* 各行の右端のマーク: **緑の丸＝本番推奨**、**赤の ×＝本番不可（デモやリプレイ等）**、**オレンジの三角＝許容だが既定外**（グレーのハイフンは対象外・OFF）。
  **本番フライト前に赤の × が無いことを確認してください**。
* 地図拡大率は NAV 画面でボタンの**ダブルクリック**でも変えられる（標準 scaleindex=3 / 画面幅約 18km で緑）。
  受信モードでは送信機の縮尺に合わせず、`Map scale` の行に送信機の縮尺を `(S: 18km)` と添える（適切なら緑・要変更なら赤・未着は灰の `(S: --)`）。
* 設定は SD の `settings.txt` に自動保存。**DEMO / REPLAY モードは保存しない**（再起動すれば必ず本番航法へ戻る）。
* **`REPLAY/DEMO`** の行で、リプレイするファイル（新しいものが上）とデモの地点（BIWAKO / SHIRAHAMA / KASAOKA / FUJIGAWA / TOKYO / OSAKA）を選ぶ。
  短押しで移動、長押しで決定。先頭の `OFF (Normal GNSS)` で止まる。デモとリプレイは同時に使えない。
* 設定画面を 3 分操作しないと地図へ戻る。**地図以外の画面（IMU/ESKF・GNSS 詳細・VARIO・WIRELESS など）を出したまま動き出すと**（自機の対地 2m/s 以上が 5 秒）地図へ戻る（降下する 2 音。受信モードと PC 接続の画面は対象外）。
* **フッター（画面下 3 行）**: 電池（または充電の残り時間）、CPU・気圧センサーの温度、`VEML 123lx  BL 35% AUTO`（照度・点灯率・その決まり。
  照度センサーが応答していれば緑の丸、無ければ赤の ×）。起動画面の後半ページ（無線の結果）の右下にも `VEML:OK 123lx` / `VEML:NG`。

### READY になる条件

**まず機体で確認します。** NAV でスイッチを長押しすると、設定画面の右上に判定が出ます。

| 今見えている表示 | 次にすること |
|---|---|
| 機体に `NOT READY` | 続く項目名を確認。例えば `USB` なら機体の USB ケーブルを外す。`SCALE` なら下の会場表で縮尺を確認する。 |
| 機体に緑の `READY` | 機体のチェックは完了。初回はそのまま地上で静止し、「準備完了」の音声を確認する。 |
| ボート・ピットに `RX: SD` | ボート・ピットの受信機で SD カードの認識を確認する。 |
| ボート・ピットに `TX CFG: SCALE` | 機体側で地図の縮尺を確認する。受信機の拡大率は自由。 |
| ボート・ピットに `TX CFG: WAIT` | 送信機の設定結果を受信するまで待つ。表示が続けば、受信機の無線画面で無信号・グループ違い・送信機の重複を確認する。 |

待機中の NAV にも不足項目が出ます。デモ・リプレイは判定対象外です。

#### 1. 会場の設定を合わせる

| 会場 | 目的地（`DEST`） | 航法モード（`MODE`） | 地図の縮尺（`SCALE`） |
|---|---|---|---|
| 琵琶湖の大会 | `PLATHOME` | `Auto 10km` | 標準（画面幅約 18 km）のみ |
| 笠岡の試験飛行 | 同じ会場内。例：`KASAOKA03`、`KASAOKA21` | `Fly into` または `Fly away` | 全6段階で可 |
| 白浜の試験飛行 | 同じ会場内。例：`SHIRAHAMA16`、`SHIRAHAMA34` | `Fly into` または `Fly away` | 全6段階で可 |

笠岡・白浜は、自機の新しい測位が会場中心から半径 5 km 以内にあると自動で選ばれます（目的地も同じ会場の半径 5 km 以内）。測位が古いときと両会場の外では大会の基準を使います。

#### 2. 不足項目を確認する

| 画面の表示 | 機体で確認すること |
|---|---|
| `DEST`・`MODE`・`SCALE` | 上の表どおりに設定し、各行が緑の丸になること。 |
| `VOL`・`SET` | 効果音量 `Volume(SE)` は 30 以上。`SET` はその他の設定行の赤い ×。オレンジの三角は許容範囲。 |
| `GNSS` | 自機が有効な 3D 測位（`gnssFixOK`）で、水平位置精度 5 m 以内、表示用測位の最終更新から 1.5 秒未満。 |
| `IMU` | SCH16T が応答していること（姿勢表示を OFF にしていても必要）。 |
| `ESKF` | 姿勢推定が収束するまで機体を静止させる。 |
| `CALIB` | IMU / ESKF 画面でマウントと較正状態を確認する。 |
| `ATT` | 地上でのロール・ピッチが設定した許容範囲に入っているか確認する。 |
| `USB`・`BATT` | USB を外して電池で動作させる。電池残量 50% 以上で、過放電ラッチと電源異常がないこと。 |
| `SD` | SD カードを認識し、使用できること。 |
| `LINK` | 送信モードで無線モジュールが応答し、送信前チェックが実行中・スキップでなく、同じチャンネルに同一・別グループの送信機がいないこと（雑音だけの警告は許容。無線 OFF では対象外）。 |

`ESKF`・`CALIB`・`ATT` は姿勢機能が ON のときに確認します。

**「準備完了」の音声**は、全項目がそろい、自機の対地速度が **1.0 m/s 以下で 5 秒**続くと 1 回鳴ります（新しい測位で確認するので、測位が止まっても発報しない）。
鳴った後は、不足が 60 秒以上続き、再び条件がそろって静止すると読み上げます。

#### 3. 受信機では RX と TX CFG を確認する

| 表示 | 確認している機器と条件 |
|---|---|
| `RX: OK` | 受信機自身の SD と電源が正常で、無線モジュールが応答し、重複のない送信を受信中。送信機の目的地が受信機に見つからなければ `DEST`。電池動作時は残量 50% 以上（USB 給電も可）。電源異常・高温充電・過放電ラッチは `BATT`。受信機自身の縮尺は自由。 |
| `TX CFG: OK` | 送信機が会場に応じて判定した目的地・航法モード・効果音量・縮尺・その他の設定がすべて適切。機体全体の `READY` は機体の設定画面で確認する。 |
| `TX CFG: WAIT` | 送信機の設定結果を確認できていない（起動直後・無信号・期限切れ・送信機の重複など）。 |

無線データを解析するときは [TX CFG のビット割り当てと復号例](docs/pons_link.md#tx-cfg-bits) を参照してください。

### 画面の明るさ（バックライト）
輝度スイッチと照度センサー（VEML7700、ケースカバー基板）で決まります。設定画面のフッターの名前で示します。

| 表示 | 条件 | 点灯率 |
|---|---|---|
| `SW BRIGHT` | 輝度スイッチ High | 常に 100%（待機中の減光もしない） |
| `AUTO` | 輝度スイッチ Low・照度センサーあり | 照度の対数で比例（曲線は下の `AUTO Brightness`）。時定数 2 秒で追う |
| `LAST LUX` | 照度センサーが途中で読めなくなった | 最後に読めた照度のまま |
| `NO SENSOR` | 照度センサーが一度も読めていない | 5% 固定 |
| `IDLE DIM` | 待機中の自動減光（照度センサーがあるとき） | 5%（暗い所では `AUTO` の値を超えない） |

* **`AUTO Brightness`**（設定画面。`settings.txt` の `auto_brightness:ECO` / `BRIGHT`、既定 ECO）:

  | 照度（センサーの読み） | 10 lx | 100 lx | 1000 lx | 20000 lx | 50000 lx 以上 |
  |---|---|---|---|---|---|
  | `Eco` | 19% | 34% | 50% | 70% | 100% |
  | `Bright` | 35% | 68% | 100% | 100% | 100% |

  どちらも 1 lx 以下は 3%。Eco は曇りの昼間（約 20000 lx）を 70% で読めるのが基準。lx は窓越しのセンサーの読みなので照度計とは合わない（フッターの `VEML` を見る）。
  約 2900 lx を超えると感度を 1/32 に切り替え、約 12 万 lx まで測る（1500 lx を下回ると戻す）。
* **待機中の自動減光**: 対地 0.3 m/s 未満・IMU が静止・照度が急に下がっていない、が 30 秒続くと減光し、画面の中央に `DIM MODE` と戻し方を出す
  （地図以外の画面ではその上に重ね、減光の間は描き直さない）。ボタン・輝度スイッチ High・対地 0.6 m/s 以上・IMU の動き・手の動き（照度で見る）で戻り、
  戻ってから 30 秒は減光しない。手の動きは、直近 1 秒の最大から 50% 以上下がる（かざす）か、30% 以上下がって 1 秒以内に 30% 以上戻る（あおぐ）
  （変化量 5 lx 以上のとき。50 ms ごとに読む）。雲の縁ではまず反応しない。
  USB 給電中・リプレイ／デモ中・電源の警告中・地図に通知の箱が出ている間（受信機の NO SIGNAL を含む）は減光しない。
  受信機のミラー中は**送信機も止まっている**（fix があって 0.3 m/s 未満）ことが条件で、送信機が 0.6 m/s 以上か fix を失うと戻る（波で揺れるボートでは IMU が静止にならないので減光しない）。
* **電池低下**: 3.5V 以下で 4 秒点灯・4 秒消灯、3.0V 以下で 2 秒点灯・10 秒消灯をくり返す（フッターに `SAVER` / `SAVER2`）。
* 値は `settings.h` の `TFT_BL_*` / `BL_AUTO_*` / `BL_ECO_*` / `BL_DIM_*`、動きは `backlight.cpp`。

### IMU / ESKF 画面（点検と較正）
2 ページ構成（短押し＝カーソル移動、長押し＝実行）。操作する項目はすべて 1 ページ目にあります。
* **1 ページ目（点検手順）**:
  1. `SET PITCH`: 機体の現在ピッチの申告値（-3.5〜+2.0°、0.5° 刻み）。本番プラットホーム（-3.5°）でも申告値に合わせれば正しく水平較正できる。
  2. `SET ROLL`: ロールの申告値（通常 0°。ウィングロー保持時のみ）。
  3. `APPLY`: ゼロ点較正。ボタンを離して 1 秒後に実行（押したときの揺れを避ける）。
  4. `Roll/Pitch/Yaw func`: 姿勢機能の一括 ON/OFF。
  5. `Roll trim during flight`: 直進中のロール自動トリムの ON/OFF。
  6. `Wind estimate`: 風推定の ON/OFF。
* **2 ページ目（見るだけ）**: 生ジャイロ・加速度と静止判定、ESKF 内部診断・ヨー精度・`level offset`（前回 APPLY 日時）。
* 右上のマークと設定画面の `IMU / ESKF detail` 行のマークは同じ判定（ESKF 収束・姿勢機能 ON・自動ロールトリム ON・トリム累積が小さいで緑の丸、要 APPLY で赤の ×。
  収束までは設定画面の行もオレンジの三角）。

---

## 警告音・警報

詳細は **[音仕様 (docs/pons_sound.md)](docs/pons_sound.md)** を参照してください。

* **航路・コース警報**: 15° 以上の針路変化で Chime＋「トラック」、向かうべき方位（TC）からのずれ放置で 4Chime＋「進路、右(左)に旋回」（修正中は停止。
  Auto 10km の往路・復路が飛行中に切り替わってから 3 分は音を出さず、画面の円弧・矢印だけ）。
* **バンク角警告**: ロール絶対値が 4° を 1 秒超えると「バンク！バンク！」。
* **待機中姿勢ズレ / 較正警告**: 地上静止中に申告値から 3° ずれが 60 秒続くと警告。日付をまたぐと再較正を促す音声。
* **電源・安全警報**: 電池 3.5V 未満で「バッテリー低下」＋バックライト点滅。過放電（3.0V 未満）ラッチ時は次の USB 接続で充電禁止ロック。高温充電（45°C 超）は抜去警告。

---

## 大会本番での使い方（Auto 10km モード）

1. 目的地を **PLATHOME**、Navigation Mode を **Auto 10km** に設定。
2. プラットホーム上で右上が緑の `READY` となり、「準備完了」が鳴ることを確認。
3. 発進時は自動で `10K AWAY`（往路）となり、プラットホームから離れる最短距離の方角へ誘導。
4. プラットホームから 10.475km 離れると自動更新音が鳴り `10K INTO`（復路）へ反転。目視でパイロン旋回を終えるまではコース警報を無視し、旋回後に誘導線へ合流。
5. 復路でプラットホームから 1.5km 以内に入ると再び `10K AWAY` に切り替わり、1km パイロン探索を支援。
* 4・5 の切り替えから **3 分はコース警報の音を鳴らさない**（画面の円弧・矢印・`Turn` の箱は出る。`AUTO10K_COURSE_MUTE_MS`）。3 分を過ぎてもずれたままなら鳴る
  （最初の音は 3 分〜3 分 30 秒ほど）。止めるのは動いている間（測位あり・対地 2 m/s 以上）に切り替わったときだけ。
* 折り返し状態は SD に保存されるため、飛行中に電源再起動しても直前のモードに戻ります。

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

> 発注用 BOM・JLCPCB 発注手順・手実装手順は **[docs/hardware.md](docs/hardware.md)**、次の基板（v8）の候補は [docs/hardware.md §5](docs/hardware.md#5-次の基板v8の候補)。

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
├── rtc_backup.txt                # GNSS の時計の電池（BT1）の残りの推定（5 分ごと。消してもよい）
├── gnss_dbd.bin                  # GNSS の航法データベースの写し（止まっているとき 30 分ごと。消してもよい）
├── mapdata.csv                   # 独自追加地図（KML 変換データ）
├── destinations.csv              # 追加目的地（名前, 緯度, 経度）
├── override_pilon_coordinate.csv # パイロン座標の上書き
├── data/                         # 自機の飛行ログ CSV（2Hz）
├── received/                     # PONS Link で受信した他機ログ CSV
├── imuraw/                       # 生 IMU バイナリログ（250Hz）
├── trash/                        # Re:PONS の「SD の整理」で移したログ（戻せる。空にするまで場所を取る）
└── log.txt                       # 起動・診断・通信イベントログ
```

* **`settings.txt`** は本体が保存のたびに書き直す（書き込んだコメント行は消える）。`settings.new` に書き切ってから入れ替え、途中で止まったら `settings.tmp` を戻す。
* **SD の整理**: Re:PONS の「🧹 SD の整理」で、本体が書いた名前のログ（`data/`・`received/` の `YYYY-MM-DD_HHMM.csv`、`imuraw/*.bin`、`log.txt`）だけを
  **ゴミ箱（`trash/`）へ移す**・**戻す**・**空にする**。設定・地図・目的地などと、名前の形が違うファイルは扱わない。移す・空にするには
  **本体の画面に出る 4 桁の番号**と**パスワード**（`settings.h` の `PONS_SD_WIPE_PASSWORD`。いまは `deletealllog`）が要る。戻すとき同じ名前があれば `_r<回>` を付ける。
  仕組みは [docs/pons_webserial_protocol.md](docs/pons_webserial_protocol.md) §4 (10)。
* **飛行 CSV フォーマット (`data/*.csv`)**: 2Hz 記録
  ```csv
  latitude,longitude,gs,TrueTrack,GNSS_Altitude,KF_Altitude,KF_Vspeed,pressure,voltage,numsat,date,time,lux,backlight,
  roll,pitch,yaw,pitch_avg,roll_trim,yaw_acc95,wind_mps,wind_dir,tas_mps,hdr,alpha_avg
  ```
  `tas_mps` は推定 IAS\*（大きい枠の設定にかかわらず書く。出せないときは空欄）、`hdr` は大きい枠に出していたもの
  （0 = 真方位、1 = 旧平均ピッチ、2 = 推定 IAS\*、3 = 上下限、4 = 地上、5 = 旧 V/S 札、6 = IAS\* 欠測、7 = 平均迎角）、`alpha_avg` は平均迎角 [度]。
  リプレイはこの 2 列で当時の画面を出す（いまの係数で計算し直さない）。受信ログ（`received/`）は同じ列のあとに機体の速度精度 `sacc_mps`
  （8 発に 1 回届いた値。0.5 m/s 以上は 0.25 刻み、分からなければ空欄）。
* **目的地の追加 (`destinations.csv`)**: 1 行に `名前,緯度,経度`（例: `KARASU30,34.637688,136.546832`。`#` の行は注記）。
  内蔵 8 件（PLATHOME / N_PILON / S_PILON / TAKESHIMA と TF の場所 KASAOKA03 / KASAOKA21 / SHIRAHAMA34 / SHIRAHAMA16）の後ろに、合わせて 100 件まで足される。
  **内蔵や上の行と同じ名前（大文字・小文字は区別しない）の行は足さない**（log.txt に `DESTINATIONS: skip …`）。
  Re:PONS の本体設定の「目的地（destinations.csv）」でも編集できる（反映は本体の次の起動から）。
  機体・予備機・ボートの 3 台で同じにしないと、無線で目的地が合わない（受信機に無い目的地は「未選択」）。
* **パイロン座標上書き (`override_pilon_coordinate.csv`)**: 再ビルドなしでパイロン座標を上書きできる（`PLATHOME`, `N_PILON`, `S_PILON`, `PILON_1KM`, `TAKESHIMA`。
  1 行 1 地点で `NAME,緯度,経度`）。設定画面の `Map data detail >` に `COURSE SD OVERRIDE` と出れば適用済み。Re:PONS の本体設定の「コース（パイロン）」からも変えられる（次の起動から）。
  `Map data detail >` の最初の 2 ページは内蔵地図の収録範囲の絵（赤＝最大ズーム、橙＝中精細、青＝地域）。
* **独自追加地図 (`mapdata.csv`)**: Google Earth の KML パスから `tools/kml_to_mapcsv.py` で生成。PATH 名の 1 文字目で線の色を指定
  （`r`=赤 / `o`=橙 / `g`=灰 / `m`=マゼンタ / `c`=シアン / `b`=青）。
* **GNSS の受信状態（`log.txt` の `grf` 行。60 秒ごと）**:
  ```
  120:grf n=60 jam50=0 jmax=12 agc=3300(2976-3534) noise=82 cno=31.8/19.5 trk=12.3 used=8.1 fix=100%
  ```
  `n` は 1 分に届いた MON-RF の数（60 前後。大きく少なければ GNSS が止まっていた）、`jam50` は jamInd（狭帯域の妨害の強さ）が 50 以上だった数、`jmax` はその最大、
  `agc` は AGC の平均（最小-最大）、`noise` は雑音、`cno` は C/N0 の上位 4 / 全体 [dB-Hz]、`trk`・`used` は追尾・測位に使った衛星の平均、`fix` は Fix の割合
  （値は自機の GNSS）。形を変えたら Re:PONS の log.txt の表示も合わせる（CLAUDE.md）。1 秒ごとの生の行は settings.h の `GNSS_RF_LOG_RAW` を 1 に。

---

## ツール (tools/)

### Re:PONS
**[Re:PONS](tools/repons/index.html)**（リ・ポンズ。旧名 Flight Viewer）は、ブラウザ（Chrome / Edge）だけで動く WebSerial のログの吸い出し・再生・解析ツールです。

* **再生と解析**: 風の三角形、人工水平儀・スリップボール、横滑り角推定（$\text{Est.}\beta$）、自機／受信機（ボート）の連携プロット。
* **飛行解析**（📊。動いている区間ごと）: 鉛直 G・スペクトル・フゴイド・ダッチロール（機首方位の揺れの周期を速さごとに）・生 IMU とケイデンス。
  作り直しの計画は [docs/pons_repons_analysis_plan.md](docs/pons_repons_analysis_plan.md)。
* **log.txt を見る**: 起動ごとに分けて日時・版・最初の測位・エラーと警告の数を並べ、毎分の行（電池・GNSS の受信・CPU 温度・IMU・BT1・充電）をグラフにし、
  行を種類と重さで色分けして検索・絞り込みできる。1MB を超えたらふだんは最新の 1MB だけ取る（`PONS:GETTAIL`）。
* **本体設定**: 推定 IAS\* の係数・目的地（destinations.csv。内蔵の 8 件は見るだけ）・コース（パイロン）の編集。反映は本体の次の起動から。
* **SD の整理**: 上の「SD カードの構成」。
* **ライブ配信**: 「📡 ライブ配信」で開く操作の窓から、USB でつないだ**受信機**の行で**機体の画面を本体と同じ見た目で描き直し**、OBS には配信の窓（画面とボートの帯）と
  グラフの窓（G/S・IAS\* と平均 α・平均 P・γ の 30 秒）を取り込む。受けた行の保存と再生、作り物の飛行の「🎬 デモ」もある。アプリとして入れる（PWA）は推奨しない。
  → [docs/pons_live_stream_plan.md](docs/pons_live_stream_plan.md)（行の形は docs/pons_webserial_protocol.md §4 (9)）
* **ファイル**: `index.html`（画面と版数）・`repons.css`・`player.js`（再生・地図・CSV）・`gauges.js`（計器・グラフ）・`serial.js`（PONS との接続）・
  `logview.js`（log.txt）・`settings_editor.js`（本体設定）・`dest_editor.js`・`sd_wipe.js`・`hooks.js`・`analysis_*.js`・`olddata_open.js`・`video_sync.js`・
  `live*.js`（ライブ）。CSS と JS は index.html が版数付きでこの順に読む。

### 解析スクリプト
* `tools/flight_report/flight_report.py`: 飛行のあとのレポート。SD をコピーしたフォルダ（log.txt と data/）を渡すと、飛行 CSV ごとに
  動いた区間ごとの GNSS の上下速度の門（`vsi gnss` の `innov=`・`consist=`）・加速度のガード・発進の前後のピッチと ESKF の行を
  1 枚の HTML（`analysis/flight_report_*.html`）にまとめる。log.txt の時刻は各起動の `GNSS TIME:` の行で合わせる（無い起動は使わない）
* `tools/logcsv2kml4earth.py` / `logcsv2tourkmz.py`: Google Earth 用 KML / KMZ 変換
* `tools/createmovie_csv2mp4.py`: 飛行再現 MP4 動画生成
* `tools/flightanalysis/`: スペクトル解析、フゴイド周期・過負荷 G 評価。`tas_gamma_check.py` は推定 IAS\* と経路角 γ の分析（大会ログの平文が要る）
* `tools/olddata/`: 2024〜2026 年の大会ログ（Re:PONS で開ける形。**公開の許可が無いので暗号化**。`python3 tools/olddata_crypt.py decrypt` で戻す。
  パスワードはチームの担当者に聞く。→ [tools/olddata/README.md](tools/olddata/README.md)）
* `tools/imulog/`: SD の生 IMU ログ（`imuraw/*.bin`）の解析。`decode_imulog.py`（読み出し）、`eskf.py`（機上の姿勢 ESKF の PC 版）、
  `vario.py`（機上のバリオ KF の PC 版。`--flight-csv` で機上の V/S と比べる）、`merge_flight.py`（飛行 CSV との結合）、
  `cadence.py`（前後の加速度の振動からケイデンスを推定。人力機では未確認）など

### アセット・ファーム生成
* `tools/vectormap/build_vectormap.py`: OpenStreetMap から内蔵ベクタ地図データを生成
* `tools/gen_wav_flash.py`: 音声 WAV を FLASH 焼き込み用 C++ データへ変換
* `tools/gen_guide_flash.py`: 案内画像（`tools/imu_guide/*.svg`・`tools/tas_guide/*.svg`）を FLASH 焼き込み用 C++ データへ変換（`--render` で SVG を PNG に、`--check` で一致を検査）

### 単体テスト・検証
* `tools/check_release.py`: リリース前設定・FLASH アセット CRC・全ホスト単体テストの一括検査
* `tools/attitude_test/`: PC 上での 250Hz ESKF アルゴリズム検証
* `tools/wire2_test/`: PONS Link Wire2（32B フレーム・8 回転枠・ビーコン）
* `tools/vario_test/`: バリオ 3 状態 KF・鉛直加速度ガード・MS5611 復帰 reinit
* `tools/dbd_test/`: GNSS 航法データベース（MGA-DBD）保存・復元・時刻注入
* `tools/airdensity_test/`: 風の推定の気温・気圧補正
* `tools/sch16t_test/`: Pico 2 を用いた SCH16T-K01 単独 SPI テスト用スケッチ

---

## 着水（水没）後の処置

1. 電源を即座に OFF にし、外装ケースを開けて水分を完全に拭き取る。
2. バッテリー端子および TFT フレキを取り外し、基板を無水エタノールで洗浄。
3. シリカゲルを入れた密封袋で数日間徹底乾燥（湿度 20% 以下推奨）。
4. GNSS バックアップ電池（MS621FE）およびスライドスイッチは腐食しやすいため点検・交換を推奨。

---

## 既知の動き（直していないもの）

いまのファームに残っている動きと、そのときの扱い。直す予定は [TODO](docs/pons_todo.md) §5、直さない理由は [TODO メモ](docs/pons_todo_notes.md) §7。

| 動き | 扱い |
|---|---|
| 飛行中に固まると自分では戻らない（ウォッチドッグは起動の間だけ） | 電源を入れ直す。地図が出るまで約 10 秒 |
| 機体で Auto 10km の折り返し（INTO）の保存が SD の不調などで失敗すると、そのあと復路で再起動したときに往路（離れる向き）から始まる | 保存の失敗と復路での再起動が重なったときだけ。起きたらナビモードを FLY INTO にする |
| Auto 10km の 10.975 km の円は、選んでいる目的地にかかわらず PLA が中心（[pons_navigation.md](docs/pons_navigation.md) §12） | 目的地は PLATHOME で使う |
| 設定画面の `Battery Time` は明るさを見ない（満充電で 240 分の直線）。夏の晴天は自動調光でもほぼ最大の明るさで、満充電でも約 2.3 h | 本番は満充電から。日なたや High では表示より短い |
| `destinations.csv` と `override_pilon_coordinate.csv` を手で書くと、打ち間違いの座標が通ることがある（`35,E136` は経度 0、`nan` はそのまま） | Re:PONS の本体設定から書く（目的地は数でない値を通さず、パイロン座標は打ち間違いを確かめる） |
| 受信機の MAX G/S は、受けたフレーム（1 秒ごと）から受信機が自分で出すので、機体の値と少しずれる（上にも下にも） | 正しい値は機体の画面と CSV |
| ボートの GNSS が止まっても、受信機の地図・受信 CSV・ライブの距離はボートの最後の位置のまま | ボートの位置と距離が動かなくなったら、ボートの GNSS を疑う |
| 機体の GNSS が止まった間、ライブ配信は機体の止まった位置のまま（[pons_link.md](docs/pons_link.md) §5.4） | 配信の画面が止まったら、受信機の画面を見る |
| ライブのグラフの窓は、パイロットがヘッダーに平均迎角を出していると、地上でも IAS\* の線が灰色にならない（[pons_live_stream_plan.md](docs/pons_live_stream_plan.md) §10.8） | この設定は使う予定がない |
| リプレイを x20 で見ると、方位変化の警告音（track.wav）が鳴りすぎる | x1 か x2 で見る |
| SW を OFF にした直後、受信機の右上が約 1 秒 `s0`（赤）になり、受信 CSV に低い電圧が 1 行残る。音は鳴らない | 無視してよい |
| 電源 ON の直後にバックライトが一瞬光る | 正常 |
| 内蔵の目的地の名前の綴りが `PLATHOME`（プラットホーム） | そのまま使う |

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
* **Wind and estimated airspeed (IAS\*, the IAS at 30 °C)** without an airspeed sensor, from the averaged pitch angle and GNSS ground speed.
* **Variometer**: a Kalman filter fusing vertical acceleration and an MS5611 barometer.
* **PONS Link**: 920 MHz LoRa telemetry (E220-900T22S(JP)) that mirrors the pilot's screen on the chase boat.
  About 150 m practical range on the device (350 m maximum for the bare module in a low-noise test).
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
