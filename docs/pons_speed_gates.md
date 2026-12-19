# 対地速度で切り替わるもの（開発者向けの索引）

<!--
File    : docs/pons_speed_gates.md
Project : PONS v7.1 / v7.2
Role    : 対地速度の門の一覧。値と理由は settings.h の各定数のコメントが正で、ここは索引（2026-12-19 に README から移した）
Author  : MasaoC (@masao_mobile)
Updated : 2026/12/19
-->

値と理由は `settings.h` の各定数のコメントが正で、ここは索引。門を足す・変えるときはこの表も直す。
**「飛んでいる」の門は 2 m/s、地上へ戻す側は 1 m/s** にそろえてある（強い向かい風では対地 2〜3 m/s で飛ぶことがある）。3 m/s に残っているのは、
間違えると次の飛行まで残るもの（自動ロールトリム）と、向きが 90°・180° ずれるもの（ヨーを航跡で入れる）だけ。

「自機」は自機の GNSS（`gnss_get_own_fix()`。ミラー・デモ・リプレイの値は使わない）、「表示の供給元」は `get_gnss_mps()`（ミラー中は機体、デモ中は仮の値）、
「信用できる GNSS」は ESKF が sAcc などで選んだ測位、「ESKF」は ESKF が積分した速度 `v_`。

| 対地速度 | 何が起きるか | 続く時間 | 見る速さ | 定数 |
|---|---|---|---|---|
| 0.2 m/s | ESKF が「止まった／動いている」とみなす（加速中は重力へ寄せない門） | — | 信用できる GNSS | `ESKF_ACCEL_GNSS_STOP_MPS` / `ESKF_ACCEL_GNSS_MOVING_MPS`（動いている側は sAcc × `ESKF_ACCEL_GNSS_MOVING_SACC_K` が大きければそちら） |
| 0.2 m/s 以下 | リプレイの「飛行区間のみ」で飛ばす静止の行 | — | CSV の gs | `REPLAY_MIN_GS` |
| 0.3 未満 / 0.6 以上 | 待機中の自動減光に入る／抜ける | 入るのは 30 秒 | 自機（受信機のミラー中は自機と送信機の両方） | `BL_DIM_SPEED_ENTER` / `BL_DIM_SPEED_EXIT` |
| 0.8 m/s | ヨーの 2D 相関（発進加速）の積算を始める | — | 信用できる GNSS | `ESKF_YAW_CORR_MIN_GS_MPS` |
| 1.0 m/s 以下 | 本番前チェックの「止まっている」（準備完了の読み上げ）・GNSS の DBD の吸い出し | 読み上げ 5 秒・DBD 30 秒 | 自機 | `READY_STILL_MPS` |
| 1.0 m/s 以下 | 地上の姿勢チェックと APPLY（水平較正）を受け付ける | — | 表示の供給元（デモ・リプレイ・ミラー中は別の扱い） | `LEVEL_CALIB_MAX_MPS` |
| 1.0 m/s 未満 | ESKF の「地上」（止まっている間の再水平化・ゼロ点の学習など） | — | 信用できる GNSS | `ESKF_GROUND_MAX_GS_MPS` |
| 1.0 m/s 未満 | 推定 IAS\* を地上の横線に戻す | 5 秒 | 表示の供給元 | `IAS_GND_GS_MPS` / `IAS_LAND_HOLD_MS` |
| 1.0 m/s 以下 | 風を捨てる | — | ESKF | `WIND_MIN_SPEED_MPS` |
| 1.5 m/s 超（3·sAcc が大きければそちら） | 移動中: 充電ポップアップを出さない・「SW OFF のまま充電」を見ない | 3 秒（戻るのは 30 秒止まってから） | 自機 | `CHARGE_SW_MOVING_MPS` |
| 2.0 m/s | ナビの警告と表示（コース逸脱の積算・航跡 15° の警告・旋回の音と色・ヘッダーの文字の灰色・Auto 10km の切り替えでコース逸脱の音を 3 分止めるか） | — | 表示の供給元 | `NAV_MIN_GS_MPS` |
| 2.0 m/s 以上 | 地図以外の画面を出したまま動き出したら地図へ戻す（最後のボタン操作から 10 秒後。IAS\* 曲線は 60 秒） | 5 秒（IAS\* 曲線は 60 秒） | 自機 | `SCREEN_MOVING_EXIT_GS_MPS` |
| 2.0 m/s 以上 | 推定 IAS\* の `GROUND` を `WAIT 10s` に、続いたら横線も外す | 札はすぐ・線は 10 秒 | 表示の供給元 | `IAS_AIR_GS_MPS` |
| 2.0 m/s 超 | 直進中の風を更新する（表示までにおよそ 10 秒） | — | ESKF | `WIND_UPDATE_MIN_SPEED_MPS` |
| 2.0 m/s 以上 | ヨーを 2D 相関で確定する（相関の門を全部通ったときだけ） | 1 秒 | 信用できる GNSS | `ESKF_YAW_INIT_CORR_MIN_SPEED_MPS` |
| 2.0 m/s 以上 | 受信機（ボート）の自船の方位を出す | — | 自機 | `OWNPOS_TRACK_MIN_MPS` |
| 3.0 m/s 超 | 直進中の自動ロールトリム（覚えた値は SD に残る） | 60 秒の窓が 2 回 | ESKF | `ROLL_TRIM_MIN_SPEED` |
| 3.0 m/s 以上 | ヨーを航跡で入れる（相関で外れたとき）・置き直したあとの方位を航跡で確かめる・止まれないまま動き出したときの水平化 | 1 秒 | 信用できる GNSS | `ESKF_YAW_INIT_MIN_SPEED_MPS` |
