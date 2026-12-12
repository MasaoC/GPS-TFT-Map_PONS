# TODO（やること・後回しにしていること）

<!--
File    : docs/pons_todo.md
Project : PONS v7.1 / v7.2
Role    : 残っている作業の一覧。1 項目 1〜2 行。経緯・数字・確かめ方の詳細は pons_todo_notes.md。
Updated : 2026/12/12
-->

**済んだら行を消す。増えたら足す。** 1 項目は 1〜2 行。詳しいことは [pons_todo_notes.md](pons_todo_notes.md)（「メモ §n」）か各行のリンク先。
**ファームは出荷した 1.19 のまま触らない**（2026-12-07、ユーザー。実物を出荷した）。ファームの直しが要るものは §5 に書き留めるだけにする。
例外: 2026-12-07 に特例で 1.20（TF の場所 4 件を内蔵・SD の同じ名前を足さない・Re:PONS で destinations.csv を編集）。
v7（BNO085）の基板は廃止（2026-11-22）。v7 での確認とファームの持ち込みはしない。

並べ方: **§1 飛行のログで見ること**、§2 出荷した版を机の上で確かめる、§3 文書・設定、§4 Re:PONS・PC の道具（ファームの外で直せる）、
§5 次のファームの改版で、§6 保留。

---

## 1. 飛行のログで見ること（Step 5）
SCH16T は Step 5 が済むまで飛ばさない → [sch16t_design.md](sch16t_design.md) §6
- [ ] Step 5 飛行（試験飛行・大会）。**立ち会わず、ファームも直せない**ので、ログで確かめて次の改版（§5）へ回す。
  見ること: GNSS の上下速度（`vsi gnss` の `innov=`＝湖面の反射、食い違いの門 `consist=`）、加速度のガード（`VARIO: IMU accel ignored`）、離陸直後のピッチ

## 2. 出荷した版（1.19）を机の上で確かめる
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
- [ ] 推定 IAS\* の V0・K・上下限の解析値を `settings.txt` へ
- [ ] 利用者向けの「既知の動きと回避策」（直さないと決めたもの・ファームで直すまで残るもの。§5・§6 から拾う）

## 4. Re:PONS・PC の道具（いつか）
- [ ] 飛行のあとのレポート: log.txt と CSV から §1 で見る項目（`innov=`・`consist=`・加速度のガード・離陸直後のピッチ）を 1 ページに
- [ ] GNSS の衛星数を PC の再現（vario.py）に使う: 飛行 CSV の `numsat` を生ログと時刻でつなぐ（vAcc はログに無いので §5）→ メモ §6
- [ ] ライブ配信: 機体の GNSS が止まって受信機が自機の値に切り替えた間（1.21）、LN が止まるので配信は機体の止まった位置と最後の LN のまま
  （取り消し線・NO GNSS が出ないことがある）。LS の帯に印を足すか → [pons_link.md](pons_link.md) §5.4

## 5. 次のファームの改版で（いまは触らない）
- [ ] v7.2 基板が届いたら: `PONS_MAINBOARD_REV` = 72 で焼き、満充電で数日〜数週間切ってから起動して `RTC BACKUP CHECK: ok` か、
  充電ポップアップの `Fast GPS <2d, clock 3mo`、回路が動き出す・止まる電圧（約 3.92V / 3.83V）→ [pons_charge_estimation.md](pons_charge_estimation.md)
- [ ] ライブのグラフの窓: パイロットがヘッダーに平均 α を出す設定のとき、地上でも IAS\* の線が灰色にならない（ファームの LN に地上の印が要る）。
  使う予定はない（2026-12-03、ユーザー）→ [pons_live_stream_plan.md](pons_live_stream_plan.md) §10.8
- [ ] GNSS の vAcc をログに足す（PC の再現でバリオの条件を見るため）→ メモ §6
- [ ] ESKF にジャイロの感度の誤差を持たせるか（何周も回る旋回の途中で GNSS を切ると、方位のずれが σ の 1.4〜2.9 倍）→ メモ §6
- [ ] SCH16T の健全性（CRC エラー・STAT・飽和）を 60 秒ログへ、セルフテスト → [sch16t_design.md](sch16t_design.md) §8
- [ ] 描き直しを速くする（重ね描き `ovl` 28〜39ms が大きい）
- [ ] リプレイの x20 で方位変化の警告（track.wav）が鳴りすぎる
- [ ] 設定画面の `Battery Time` は明るさを見ない（満充電 240 分の直線。`BAT_FULL_RUNTIME_MIN`）。夏の晴天は自動調光でもほぼ最大の明るさ（約 2.3 h）なので、
  50% で「2h 0m」と出ても実際は半分ほど。数字は夏の日なたの CSV（`lux`・`backlight`）で決める（説明書は「本番は満充電から」「日なたや High では短くなる」で済み）
- [ ] 飛行中に固まったら戻らない（動いている間のウォッチドッグが無い。入れるなら転送中は外す）。飛行中の再起動は地図まで約 10 秒（起動のアニメ。
  電源 ON 以外の再起動では飛ばす手がある）
- [ ] MAX G/S（5 分の値も）が送信機と受信機で少しずれる。受信機は届いたフレームの G/S から自分で出す（gnss.cpp の `maxgs_link`）。送信機は 2Hz の毎回、受信機は
  1 秒に 1 回（アッパーはもっと間遠）なので、たいてい受信機が同じか少し低い。sAcc は電波に無く 1.0 m/s 超も入れるので、まれに高い。直すなら送信機の値を電波で送る
- [ ] 風の推定で横滑り角 β（推定値）も考える。いまは β = 0（対気速度の向き＝機首方位）とおき、直進中だけ更新している（attitude.cpp の風の推定。
  β があると風の誤差は 対気速度 × sin β）。直すときは tools/imulog/eskf.py も同じに
- [ ] 本運用のあと、推定値の名前を IAS\* にそろえる（画面は 1.20 で済み）。名前の付け替えだけの単独コミットで: 識別子（tas.cpp・`TasHdr`・`HDR_TAS_*`・
  `attitude_get_tas`・Re:PONS の `csvTas` など。live_screen.js と run_live_tests の見張りの表も）・log.txt の `TAS GAMMA:`・試験の表示文（run_live_tests・vario_test・
  attitude_test）（コメント・文書・案内画像の見出しは 2026-12-10 に済み）。
  CSV の `tas_mps`・設定のキー `header_tas`・音声のファイル名は変えない（古いログ・SD の設定が読めなくなる）→ [pons_tas.md](pons_tas.md) §1.1

航法レビューの残り（②〜④は次回改版の候補。対応は任意）。
- [ ] ② 艇側GNSSの鮮度を地図・受信CSV・ライブ距離に反映する。機体の送信を続けて艇側GNSSだけ止め、1.5秒後に艇位置・距離が欠測となり、測位再開で戻るか。
- [ ] ③ 機体のAUTO10K折り返し保存を、最新フェーズの書き込み成功まで再試行する。キュー満杯とSD書き込み失敗を個別に試し、回復・保存後の復路8 kmでの再起動で `INTO` に戻るか。
- [ ] ④ 手編集の destinations.csv で緯度・経度を個別に検査する。`TEST,35,E136`・`TEST,35,136x`・`TEST,nan,136` を除外し、`TEST,35,0` は通す。パイロン座標の上書きでも `nan` を除外する。

## 6. 保留（決めて止めているもの）
水晶を推奨品に（費用）・電源 ON 直後のバックライトの一瞬の点灯・2 台をつなぐ端子（次の改版で）・
GNSS の高度で気圧の基準を直す処理を V/S から切り離すか・BeiDou の B1I（使わない）・GNSS 基板の載せ替え（MAX-M10N / DAN-F10N）・SW OFF 直後 1 回だけ電池 0% の表示。理由はメモの §7。
