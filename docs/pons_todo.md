# TODO（やること・後回しにしていること）

<!--
File    : docs/pons_todo.md
Project : PONS v7.1 / v7.2
Role    : 残っている作業の一覧。1 項目 1〜2 行。経緯・数字・確かめ方の詳細は pons_todo_notes.md。
Updated : 2026/12/31
-->

**済んだら行を消す。増えたら足す。** 1 項目は 1〜2 行。詳しいことは [pons_todo_notes.md](pons_todo_notes.md)（「メモ §n」）か各行のリンク先。
**ファームは出荷した 1.19 のまま触らない**（2026-12-07、ユーザー。実物を出荷した）。ファームの直しが要るものは §5 に書き留めるだけにする。
例外: 2026-12-07 に特例で 1.20（TF の場所 4 件を内蔵・SD の同じ名前を足さない・Re:PONS で destinations.csv を編集）。
v7（BNO085）の基板は廃止（2026-11-22）。v7 での確認とファームの持ち込みはしない。

並べ方: **§1 飛行のログで見ること**、§2 出荷した版を机の上で確かめる、§3 文書・設定、§4 Re:PONS・PC の道具（ファームの外で直せる）、
§5 次のファームの改版で、§6 保留。§5・§6 のうち使う人に見える動きとその扱いは README の「既知の動き」に書く（ここには直し方だけ）。

---

## 1. 飛行のログで見ること（Step 5）
SCH16T は Step 5 が済むまで飛ばさない → [sch16t_design.md](sch16t_design.md) §6
- [ ] Step 5 飛行（試験飛行・大会）。**立ち会わず、ファームも直せない**ので、ログで確かめて次の改版（§5）へ回す。
  見ること: GNSS の上下速度（`vsi gnss` の `innov=`＝湖面の反射、食い違いの門 `consist=`）、加速度のガード（`VARIO: IMU accel ignored`）、離陸直後のピッチ。
  SD をコピーしたら `python3 tools/flight_report/flight_report.py <フォルダ>` で 1 枚にまとまる

## 2. 出荷した版（1.19）を机の上で確かめる
- [ ] 1.24 の遅れて読めた SD で往路・復路を上書きしない（2026-12-23）: 目的地 PLATHOME・Auto 10km で保存し、SD の settings.txt を
  `auto10k_status:AWAY` に書き換える → **SD を抜いたまま**起動し、測位して `10K INTO` になるのを待つ（10.475km より遠い場所で）→ SD を挿す。
  `10K INTO` のままで、切り替えの音がもう一度鳴らず、log.txt に `AUTO10K INTO kept (saved AWAY ignored: …)`、settings.txt が `INTO` になるか。
  SD を挿したまま入れ直す普段の起動で、目的地・モード・往路／復路が保存どおりか → [pons_navigation.md](pons_navigation.md) §6
- [ ] 1.23 の風の気温・気圧補正（2026-12-16）: 起動して GNSS の時刻が分かってから 1 分以内に log.txt に
  `AIR TEMP: …C (normal MM-DD HH:MM JST) p=…hPa ms5611 tas/ias=…` が出るか。日付・時刻・気圧（設定画面の気圧と同じか）・係数が正しいか、
  1 時間後にもう 1 行出るか、リプレイ中は出ないか。任意: 車で走り、風が 1.22 より機首方向に係数どおりずれるか → [pons_wind_airtemp_plan.md](pons_wind_airtemp_plan.md) §3.4
- [ ] 1.23 の名前の付け替え（IAS\* の意味の tas → ias。2026-12-16）: ファームは名前だけで大きさも同じ。Re:PONS で飛行 CSV を開いて IAS\* のグラフ・
  本体設定の IAS\* の曲線の絵が出るか、ライブのデモでグラフの窓の IAS\* と配信の窓の青い箱が出るか。log.txt に `IAS* GAMMA:`
- [ ] 1.22 の折り返し後のコース警報（2026-12-12）: 目的地 PLATHOME・Auto 10km でデモ（BIWAKO）を流す → 数分で `10K INTO` に変わり 4 音と
  destination_change.wav。そこから 3 分はコース逸脱の 4 音と「進路、右（左）に旋回」が鳴らず、円弧と `Turn` の箱は出る。log.txt に
  `AUTO10K INTO: course warning voice off 180s` と `COURSE WARN … (MUTED: AUTO10K hold)`。3 分〜3 分 30 秒で鳴り始めるか。東へ戻って `10K AWAY` でも同じ。
  リプレイで見るなら x1 か x2（x20 は 30 秒の休みが実時間なので見えにくい）→ [pons_navigation.md](pons_navigation.md) §7.1
- [ ] 受信機が Auto10km の往路・復路を機体に合わせるか（2026-12-09・印 `0xC8`・3 台焼き直し）: 机から 2〜8 km の点を destinations.csv に足し、2 台とも
  AUTO10K でその目的地。送信機の settings.txt を `auto10k_status:INTO`・受信機を `AWAY` にして起動 → 受信機の画面が 2 発目で `10K INTO`（誘導線も
  目的地へ向く）になり 4 音と destination_change.wav。受信機の settings.txt も `auto10k_status:INTO` に書き換わる（2026-12-10〜）。そのあと送信機を切って
  受信機を入れ直すと `10K INTO` から始まるか。古い版（`0xC4`）の送信機では受信機に `RF FORMAT MISMATCH RX C4 / LOCAL C8`
  折り返し中だけ受信を止め、復路8 km相当で再受信した場合も、機体と艇のフェーズ・誘導線が一致するか。→ [PONS Link §5.1](pons_link.md)
- [ ] 機体の GNSS が止まったら受信機が自機の値に切り替わるか（2026-12-10）: 2 台とも fix してミラー中に、送信機のアンテナを金属で覆う（または GNSS の基板を
  抜く）→ 約 10 秒で受信機に赤い箱 `SENDER GNSS LOST.` / `SHOWING OWN DATA.`・下降 2 音・地図がボートの位置・MaxGS が消える・log.txt に
  `LINK sender GNSS down -> own data`。覆いを外して fix が戻ると上昇 3 音 ×2 でミラーに戻り `LINK acquired`。AUTO10K なら覆っている間はボートの位置で判定する
- [ ] 1.20（2026-12-07・3 台焼き直し）: 目的地の一覧に KASAOKA03 / KASAOKA21 / SHIRAHAMA34 / SHIRAHAMA16 が TAKESHIMA の後ろに出るか。
  SD に同じ名前があると log.txt に `DESTINATIONS: skip …` と `… same name skipped`。Re:PONS の本体設定「目的地（destinations.csv）」で足す・消す・
  書き換える → 保存 → 再起動で一覧が変わるか（`PC DESTINATIONS saved`）。送信機で TF の場所を選んで受信機が合うか（NOT IN THIS UNIT が出ない）。
  1.19 のままの本体にも新しい Re:PONS から設定を保存できるか（目的地の欄は「ファーム 1.20 から」と出る）
- [ ] 1.20 の IAS\*（2026-12-07）: 地図上端の小箱が「IAS\*」（平均バーは IAS の上だけ）で、左の平均迎角と TT 123 が重ならないか。IMU メニューの
  `Header: IAS* (estimate)`・`IAS* curve >`、曲線の画面の見出しと下の `IAS*` と数字が重ならないか、案内の画像 1 枚目。ライブの配信の窓の小箱も同じか
- [ ] 1.18・1.19（2026-12-01）: IMU の無い受信機でミラー中に 30 秒止めて `BACKLIGHT: enter auto-dim` が出るか・DIM MODE の箱に「Tap or move」が出ないか。NOT READY（BATT など）が出ていても減光に入るか。過放電のロック画面で Re:PONS から解除できるか（違うパスワード・正しいパスワード・解除後につながり直すか）。過放電のあと電池だけで動かして SD の batt_min.txt が 0.05V ごとに書かれ、ロック画面の Lowest と Re:PONS に出るか。
  送信機の sAcc の色が受信機・ライブと同じか
- [ ] Re:PONS のライブのグラフの窓・配信の窓（2026-12-02・03）: 受信機（実機）とのライブで G/S・IAS\*・平均 α・平均 P・γ が流れるか・灰色（地上・札）・
  OBS のクロマキーと黒の色ソースで半透明に見えるか。配信の窓が操作の窓と同じ画面か・操作の窓を隠して 5 分以上デモを流しても止まらないか
  → [pons_live_stream_plan.md](pons_live_stream_plan.md) §10.8・§10.9

## 3. 文書・設定（ファームを触らずに直せる）
いまは無し。

## 4. Re:PONS・PC の道具（いつか）
- [ ] Re:PONS の解析の作り直し（操縦の記録なしで機体の性質を調べる）→ [pons_repons_analysis_plan.md](pons_repons_analysis_plan.md)。
  2 つのタブを外すのと §4.3 ダッチロールを速さごとには済み（2026-12-20）。§4.1・§4.2 は旋回が足りず閉じた。次は §5 の整理と §3 の形にそろえる
- [ ] GNSS の衛星数を PC の再現（vario.py）に使う: 飛行 CSV の `numsat` を生ログと時刻でつなぐ（vAcc はログに無いので §5）→ メモ §6
- [ ] ライブ配信: 機体の GNSS が止まって受信機が自機の値に切り替えた間の配信（[pons_link.md](pons_link.md) §5.4）。LS の帯に印を足すか
- [ ] 機体の空力（PONS の外）: ラダーの面積・上反角（・テールアーム）をどう変えるかの解析。スパイラル（定常旋回の当て舵）・低速の風見・
  尾翼の失速の釣り合いを全機の XFLR で（低速の風見は TF のログ（v7.1）のダッチロールでも）→ メモ §8

## 5. 次のファームの改版で（いまは触らない）
- [ ] v7.2 基板が届いたら: `PONS_MAINBOARD_REV` = 72 で焼き、満充電で数日〜数週間切ってから起動して `RTC BACKUP CHECK: ok` か、
  充電ポップアップの `Fast GPS <2d, clock 3mo`、回路が動き出す・止まる電圧（約 3.92V / 3.83V）→ [pons_charge_estimation.md](pons_charge_estimation.md)
- [ ] ライブのグラフの窓: ヘッダーが平均 α のときも地上で IAS\* の線を灰色に（ファームの LN に地上の印）。使う予定はない（2026-12-03、ユーザー）
  → [pons_live_stream_plan.md](pons_live_stream_plan.md) §10.8
- [ ] GNSS の vAcc をログに足す（PC の再現でバリオの条件を見るため）→ メモ §6
- [ ] ESKF にジャイロの感度の誤差を持たせるか（何周も回る旋回の途中で GNSS を切ると、方位のずれが σ の 1.4〜2.9 倍）→ メモ §6
- [ ] ESKF: 長い飛行での温度によるジャイロのゼロ点のずれ（いまは ESKF の状態と止まっている間の学習で追うだけで、温度は見ていない）
- [ ] ESKF: 低速でまっすぐ巡航している間のヨーの締まり（加減速・旋回が無いと速度の観測で方位が締まらない）。基板の候補は [hardware.md](hardware.md) §5
- [ ] SCH16T の健全性（CRC エラー・STAT・飽和）を 60 秒ログへ、セルフテスト → [sch16t_design.md](sch16t_design.md) §8
- [ ] 描き直しを速くする（重ね描き `ovl` 28〜39ms が大きい）
- [ ] リプレイ x20 の方位変化の警告（track.wav）を、飛行の時間で比べる → メモ §6
- [ ] 設定画面の `Battery Time` に明るさを入れる（いまは満充電 240 分の直線 `BAT_FULL_RUNTIME_MIN`）。数字は夏の日なたの CSV（`lux`・`backlight`）で決める
- [ ] 動いている間のウォッチドッグ（入れるなら転送中は外す）。再起動から地図までの起動のアニメ（約 10 秒）は、電源 ON 以外の再起動では飛ばす手がある
- [ ] 風の推定で横滑り角 β（推定値）も考える。いまは β = 0（対気速度の向き＝機首方位）とおき、直進中だけ更新している（attitude.cpp の風の推定。
  β があると風の誤差は 対気速度 × sin β）。直すときは tools/imulog/eskf.py も同じに
- [ ] **（2028 年の大会用）** 湖上の障害物（飛行禁止の円）への接近警告: いまの進路で 60 秒以内に円へ入るなら音声とポップアップ（設計済み・円は 5 つ・2026-12-31）。
  2027 年の大会のログと 2028 年の座標で円を見直してから入れる。音声「前方に障害物、目視で回避」の録音が要る → [pons_obstacle_alert_plan.md](pons_obstacle_alert_plan.md)
- [ ] 内蔵の目的地の名前 `PLATHOME` を `PLATFORM` に（カタカナの「プラットホーム」から来た綴り。2026-12-20）。`dest_id` は名前から作るので 3 台とも焼き直す。
  古い SD の `PLATHOME`（settings.txt の `destination:`・`override_pilon_coordinate.csv`）は読まれず上書きの座標が黙って戻るので、Re:PONS・sd/・テスト・docs・説明書もいっしょに

無線の形式を次に変えるとき（印を変える・3 台とも焼き直し）にまとめて（2026-12-14、設計だけ）→ メモ §6
- [ ] MAX G/S を送信機の値にそろえる
- [ ] 目的地の番号（`dest_index`）をやめて ID だけにする
- [ ] 過去 8 秒の最大荷重 [G] を送る

航法レビューの残り（②〜④は次回改版の候補。対応は任意）。
- [ ] ② 艇側GNSSの鮮度を地図・受信CSV・ライブ距離に反映する。機体の送信を続けて艇側GNSSだけ止め、1.5秒後に艇位置・距離が欠測となり、測位再開で戻るか。
- [ ] ③ 機体のAUTO10K折り返し保存を、最新フェーズの書き込み成功まで再試行する。キュー満杯とSD書き込み失敗を個別に試し、回復・保存後の復路8 kmでの再起動で `INTO` に戻るか。
- [ ] ④ 手編集の destinations.csv で緯度・経度を個別に検査する。`TEST,35,E136`・`TEST,35,136x`・`TEST,nan,136` を除外し、`TEST,35,0` は通す。パイロン座標の上書きでも `nan` を除外する。

## 6. 保留（決めて止めているもの）
水晶を推奨品に（費用）・電源 ON 直後のバックライトの一瞬の点灯・2 台をつなぐ端子（次の改版で）・
GNSS の高度で気圧の基準を直す処理を V/S から切り離すか・BeiDou の B1I（使わない）・GNSS 基板の載せ替え（MAX-M10N / DAN-F10N）・SW OFF 直後 1 回だけ電池 0% の表示。理由はメモの §7。
