// ============================================================
// File    : attitude.h
// Project : PONS v7 (Pilot Oriented Navigation System for HPA)
// Role    : GNSS 速度援用の姿勢 ESKF（機上リアルタイム版）。
//           tools/imulog/eskf.py と同じ数式・同じマウント補正を実装する。
//           片方を直したらもう片方も必ず合わせること。
//
// ■ なぜ必要か
//   SCH16T には融合が無いので、姿勢はここで作る。加速度計が測る「比力」を
//   鉛直とみなすだけの一般的な AHRS では、
//     ・定常旋回中はロールを過小評価する
//       （協調旋回では比力の横成分が厳密に 0 になり、加速度計にバンクが見えない）
//     ・加減速中はピッチがずれる
//   GNSS 速度から対地加速度を与えると、比力から遠心力・加減速分を差し引けるので
//   真の重力方向が求まる。実測（2026-08-18 車載。比力＝鉛直の AHRS との比較）:
//       単位前後加速度あたりのピッチ誤差  AHRS 4.4〜5.6 → ESKF 0.2〜0.5 deg/(m/s²)
//       単位旋回レートあたりのロール誤差  AHRS 0.12〜0.22 → ESKF 0.01〜0.03 deg/(deg/s)
//
// ■ 座標系（重要）
//   ワールド : ENU（X=East, Y=North, Z=Up）。
//   ボディ   : IMU のセンサー軸そのもの（settings.h の IMU_MOUNT_Q* で機体軸へ回す）。
//   q は body → ENU。フィルタ内部でマウントのズレを意識する必要はない。
//   機体軸の roll/pitch/yaw は出力時にマウント補正を通して得る。
//   GNSS は NED なので [E,N,U] = [velE, velN, -velD] に変換して渡す。
//
// ■ 状態
//   公称: q (body→ENU), v_ENU, bg (ジャイロバイアス), ba (加速度バイアス)
//   誤差 12: [dtheta(3), dv(3), dbg(3), dba(3)]
//   誤差回転はワールド系（global error）で定義: R_true = (I + [dtheta]x) R_nominal
//
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/12/16
// ============================================================

#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <Arduino.h>
#include <math.h>
#include "settings.h"

// センサー座標のクォータニオン → 機体軸のオイラー角 [rad]。
// ★ attitude.cpp と tools/imulog/decode_imulog.py が
//   **同じ変換であること。**片方だけ直すと表示とログが静かに食い違う。
// yaw はここでは数学どおりの符号（東基準・反時計回り正）で返す。
// 方位に直すのは呼び出し側だが、**必ず imu_yaw_to_heading_deg() を通すこと。**
static inline void imu_body_euler_rad(float w, float x, float y, float z,
                                      float &roll, float &pitch, float &yaw) {
    // q_body = q_sensor ⊗ q_mount
    const float mw = IMU_MOUNT_QW, mx = IMU_MOUNT_QX, my = IMU_MOUNT_QY, mz = IMU_MOUNT_QZ;
    const float bw = w*mw - x*mx - y*my - z*mz;
    const float bx = w*mx + x*mw + y*mz - z*my;
    const float by = w*my - x*mz + y*mw + z*mx;
    const float bz = w*mz + x*my - y*mx + z*mw;
    roll = atan2f(2.0f*(bw*bx + by*bz), 1.0f - 2.0f*(bx*bx + by*by));
    float sinp = 2.0f*(bw*by - bz*bx);
    if (sinp >  1.0f) sinp =  1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    // ★ **符号を反転する。**ZYX 抽出がそのまま返すのは「機首下げが正」で、
    //   この機体の約束（機首上げが正。プラットホームの申告値 -3.5 度など）と逆。
    //   2026-09-22 に実機で確認（機首上げ 20 度で -20 が出ていた）。
    //   ここを直すとピッチ警告・巡航トリム・対気速度モデルがまとめて正になる。
    pitch = -asinf(sinp);
    yaw  = atan2f(2.0f*(bw*bz + bx*by), 1.0f - 2.0f*(by*by + bz*bz));
}

// imu_body_euler_rad() のヨー [rad] → 真方位 [度]（北=0・時計回り正）。
// ★ **90 度を足すのを忘れないこと。** ワールドは ENU（X=East, Y=North）なので
//   ZYX 抽出のヨーは**東が 0**。方位は北が 0 なので、符号反転だけだと
//   **常に 90 度左を向く**。v6 のマウント補正がこの 90 度を偶然含んでいたため、
//   v7 でマウントを実測し直した 0.979 まで表に出なかった（2026-09-28 に判明）。
//   **ここを IMU_MOUNT_Q* の回転で直そうとしないこと** — マウントを機体の鉛直軸
//   まわりに 90 度回すとヨーは合うが、**ロールとピッチが入れ替わる**
//   （バンク 15 度がピッチ -15 度として出る）。
//   影響は表示だけでなく風推定（attitude.cpp の wind_e_/wind_n_）にも及ぶ。
static inline float imu_yaw_to_heading_deg(float yaw_rad) {
    // 引数が壊れていても回り続けないよう、ループではなく fmodf で畳む。
    float d = fmodf(90.0f - yaw_rad * 180.0f / (float)M_PI, 360.0f);
    if (d < 0.0f) d += 360.0f;
    return d;
}


// ---- 初期化 ----
void attitude_setup();

// ---- センサー入力（imu_feed_* 経由で呼ばれる。実体は imu.cpp）----
// ジャイロ到着で predict を回す（加速度は直近値を使う）。単位は rad/s と m/s²。
void attitude_on_gyro(const float g[3], uint32_t t_us);
void attitude_on_accel(const float a[3]);
// ★ 初期ロール・ピッチは静止中の平均加速度から作り、初期ヨーは GNSS 航跡から入れる。
//   **生ジャイロと生加速度だけで初期化できる。** 経緯は settings.h の
//   ESKF_YAW_INIT_MIN_SPEED_MPS のコメント。

// ---- GNSS 速度観測（gnss.cpp の NAV-PVT 解析から呼ぶ）----
// 引数は UBX 原義の NED（velD は下降正）。内部で ENU へ変換する。
// age_us: 測位の瞬間からこの呼び出しまでの時間 [µs]。0 なら遅れを補償しない（settings.h の ESKF_GNSS_VEL_DELAY_MS）。
void attitude_on_gnss_velocity(float velN, float velE, float velD, float sAcc, uint32_t age_us = 0);

// ---- 出力 ----
bool attitude_ready();                 // 初期化が完了して推定値が有効か
// 機体軸のオイラー角 [度]。マウント補正とゼロ点オフセットを適用済み。
void attitude_get_euler(float &roll, float &pitch, float &yaw);
// マウント補正のみ適用（ゼロ点オフセット適用前）。較正のときに使う。
// ★ **機上コードからは呼んでいないが消さないこと。** これと attitude_yaw_ready() は
//   `tools/attitude_test/` が使っていて、あれが ESKF の唯一の自動テストになっている。
void attitude_get_euler_raw(float &roll, float &pitch, float &yaw);

// ---- 診断（設定画面の IMU/ESKF ページ用）----
void  attitude_get_gyro_bias(float b[3]);    // 推定ジャイロバイアス [rad/s]
void  attitude_get_accel_bias(float b[3]);   // 推定加速度バイアス [m/s²]
// ヨーの推定標準偏差 [度]。共分散 P の該当対角成分から求める。
// ヨーは水平加速度がある間しか可観測にならないため、等速直進が続くとこの値が育つ。
// 画面表示の信頼度判定に使う（大きいときは方位を信用しない）。
float attitude_get_yaw_sigma_deg();
// ヨー精度の 95% 値 [度]（= 2σ）。表示と判定にはこちらを使う。
// 航空分野の精度表記は 95% が慣例で、1σ のまま「これ以下なら信用してよい」と
// 判断すると 3 回に 1 回は外れることになるため。
float attitude_get_yaw_acc95_deg();

// ---- 平均ピッチ [度] ----
// 瞬時値は周期 2〜6.7 秒の振動が主で std 1.23 度あるので、巡航のトリム状態はこちらで見る。
// 過去 PITCH_AVG_SEC 秒の移動平均（2026-11-07 までは時定数 10 秒の一次遅れだった）。
float attitude_get_pitch_avg_deg();
bool  attitude_pitch_avg_valid();          // 平均が PITCH_AVG_SEC 秒ぶん満ちたか（IMU が途絶えたら false）

// ---- 推定 IAS* [m/s] ----
// 平均ピッチを下の対気速度モデルで換算した値（docs/pons_tas.md）。平均が満ちていなければ false。
// clamped: 上下限（airspeed_min / max）に張り付いた。推定ではなく端の値。
// ★ 画面・無線・CSV は直接呼ばず ias.h を通す（地上と飛行中の切り替え・供給元の解決はそちら）。
bool  attitude_get_ias(float &mps, bool &clamped, float *alpha_deg = nullptr);
bool  attitude_get_alpha_avg(float &deg);         // 平均迎角 ᾱ（機体の迎角）＝ 平均ピッチ − γ [度]（SET PITCH に機体の迎角を入れて APPLY する運用。docs/pons_tas.md §3）
// V/S は IMU 側から各ジャイロサンプルの前に渡す。平均ピッチと同じ 10 秒窓で平均し、
// 窓がすべて有効なときだけ IAS* を出し、風を更新する。
void  attitude_set_vspeed(float mps, bool valid);
bool  attitude_take_gamma_event(bool &active);   // 補正が有効/無効へ変わったとき一度だけ true（ログ用）
// 任意のピッチでの対気速度（IAS* の案内の曲線を描くため。いまの係数で計算する）。
float attitude_airspeed_from_pitch(float pitch_deg, bool *clamped = nullptr);

// ---- 直進中のロール自動トリム ----
// 直進中はロールが 0 のはずなので、ズレをゆっくり戻す（誤警報の連発を防ぐ）。
// 真のバンクを消さないよう、旋回中は一切働かない。
float attitude_get_roll_trim_deg();        // 現在の累積補正量
// SD 設定からの復元用。ROLL_TRIM_LIMIT_DEG でクランプする。
void  attitude_set_roll_trim_deg(float deg);
// 設定の読み込みが終わった直後に呼ぶ。needs_apply（マウントから外した）が
// 立っていれば、復元した累積補正量を捨てる。
void  attitude_finish_settings_load();
// 自動トリムの有効/無効（設定画面で切替、SD に保存）。既定は ON。
// OFF にすると累積補正量は 0 に戻る。
bool  attitude_get_roll_trim_enabled();
void  attitude_set_roll_trim_enabled(bool on);

// ---- Roll/Pitch/Yaw 機能のマスタースイッチ ----
// ESKF から得た姿勢を「使う」機能を一括で ON/OFF する（既定 ON）。対象は
//   表示 : 平均ピッチ / P / R / Rtrim / 風矢印 / ESKF ヨー / 自機アイコンの機首向き / 偏流点線
//   警報 : バンク警報、地上ロール・ピッチチェック、マウント外れ検出
//   処理 : 自動ロールトリム、風推定、飛行 CSV への姿勢の記録
// OFF にすると見た目も動作も ESKF 導入前と同じになる。
// ESKF の計算自体は止めない（診断ページの表示と、ON に戻したときの即応性のため）。
// ★ PONS Link: 送信機が OFF なら姿勢を送らない。受信機はミラー中、**自分のこのスイッチを見ずに**
//   送信機の姿勢を出す（送信機の ON/OFF に従う。docs/pons_link.md §5）。
bool  attitude_get_rpy_enabled();
void  attitude_set_rpy_enabled(bool on);

// ---- 風の推定 ----
// 「ピッチ0度で7.0m/s」という設計前提からピッチ→対気速度を引き、
//   風ベクトル = 対地速度ベクトル - 対気速度ベクトル
// で求める。対気速度の向きは機首方位（横滑り 0 と仮定）なので、
// ESKF のヨーが信頼できるときにしか意味を持たない。判定は呼び出し側で行うこと。
//   speed_mps  : 風速 [m/s]
//   dir_to_deg : 風が吹いていく方向の真方位 [度]（北=0、東=90）
// 30 秒の平滑化が溜まる前・地上・OFF・IMU が途絶えたときは false。
bool  attitude_get_wind(float &speed_mps, float &dir_to_deg);
// 風の推定のときだけ IAS* に掛けて TAS にする係数（1.23〜。docs/pons_wind_airtemp_plan.md）。
// 既定 1.0（補正しない）。ias.cpp の wind_tas_factor_tick() が 1 分ごとに、表の気温と MS5611 の気圧から渡す。
// AIR_TAS_FACTOR_MIN〜MAX の外・NaN は 1.0 に戻す。IAS* そのもの（attitude_get_ias）と平均迎角には掛けない。
void  attitude_set_wind_tas_factor(float f);
float attitude_get_wind_tas_factor();
bool  attitude_get_wind_enabled();
void  attitude_set_wind_enabled(bool on);
// 補正が入った瞬間に一度だけ true を返す（ログ記録用）。
// applied にその回の補正量、total に累積量が入る。
bool  attitude_take_roll_trim_event(float &applied, float &total);
// ヨーの情報源。水平化しただけの状態ではまだヨーが無いことを表示・ログへ伝える。
//   ATT_YAW_SRC_NONE  … 未設定。絶対方位は無意味（表示側は eskf_yaw_reliable() で灰色にする）
//   ATT_YAW_SRC_GNSS  … GNSS 航跡から入れた
enum { ATT_YAW_SRC_NONE = 0, ATT_YAW_SRC_GNSS = 1 };
uint8_t attitude_get_yaw_source();
// ヨーが設定済みか。false のあいだは GNSS 速度観測を入れていない
// （ヨー誤差がロール・ピッチへ転嫁されるため。attitude.cpp のコメント参照）。
// ★ 機上コードからは呼んでいない。消さないこと（理由は attitude_get_euler_raw）。
bool  attitude_yaw_ready();
// センサー座標系で見た「上」方向（= 回転行列の第 3 行）。
// ★ バリオが比力から重力を抜くのに使う（imu.cpp の imu_feed_accel）。
//   戻り値 false = まだ水平化できていないので使ってはいけない。
bool  attitude_get_up_sensor(float u[3]);
bool  attitude_is_static();                  // 静止判定の現在値
float attitude_get_static_secs();            // 静止が継続している秒数
uint32_t attitude_get_gnss_updates();        // GNSS 観測を取り込んだ回数
// GNSS 速度観測が新鮮か（ESKF_GNSS_VEL_TIMEOUT_US 以内に来ているか）。
// ★ false の間は**ロール・ピッチの錨が無く、風推定も止まっている**。
//   自動ロールトリムと風推定が「飛行中の機能」であるのと同じ鮮度条件
//   （attitude.cpp の gnss_vel_fresh）。表示側は取り消し線の判定に使う。
bool     attitude_gnss_vel_fresh();
bool     attitude_gnss_good_fresh();   // 信用できる GNSS の速度が直近に届いているか（観測に使ったかは問わない）
bool     attitude_yaw_aligning();      // 向きが決まっていない・確かめ待ちか（表示の YAW ALIGN）
// 重力観測（levelling update）を取り込んだ回数。ゲートが開いているかの確認に使う。
// ★ GNSS 断中にロール・ピッチの錨になるのがこの観測。0 のままならゲートが閉じている。
uint32_t attitude_get_level_updates();
// ヨーが決まった後に、地上での再水平化に入った回数（settings.h の ESKF_GROUND_*）。
// 飛行中に増えていたら、地上の判定が飛行中に誤って成立している。
uint32_t attitude_get_ground_relevels();
// 動いているときに、60 度以上ずれた傾きを比力で置き直した回数（settings.h の ESKF_BIGTILT_*）。
// 飛行中に増えていたら、姿勢の推定が壊れていたか、条件が誤って成立している。
uint32_t attitude_get_bigtilt_relevels();
// 置き直した瞬間に一度だけ true を返す（ログ記録用）。err_deg に置き直す前の食い違い [度]、
// yaw_kept に方位を保ったか（ヨーが決まっていなかったときは false）。
// ★ 方位は捨てずに保ち、GNSS が戻ったら航跡と比べる（下の attitude_take_bigtilt_yaw_check）。
bool attitude_take_bigtilt_event(float &err_deg, bool &yaw_kept);
// 方位を GNSS で最初に入れたときの記録（log.txt の `ESKF YAW INIT` 行）。how: 0 = 発進加速の 2D 相関 / 1 = 航跡（情報不足）/
// 2 = 航跡（まとまり不足）/ 3 = 航跡（航跡と食い違い）。bias_ok = 直前の静止でゼロ点を覚えていて P_bg を小さくした
bool attitude_take_yaw_init_event(uint8_t &how, float &mag, float &coh, float &trk_diff_deg, float &sigma_deg, bool &bias_ok);
// 方位を入れた瞬間の GNSS の対地速度 [m/s]（ログ用。記録を書く時点の速さとは違う。2026-11-18 夜に走りながらの起動で gs=0.0 と出ていた）
float attitude_yaw_init_gs();
// 置き直したあと、保った方位を GNSS 航跡と比べた瞬間に一度だけ true を返す（ログ記録用）。
// diff_deg に 航跡 − 方位 [度]、reset に航跡で入れ直したか（ESKF_BIGTILT_YAW_CHECK_DEG を超えていた）。
bool attitude_take_bigtilt_yaw_check(float &diff_deg, bool &reset);
// IMU が途絶えて戻ったのを扱った瞬間に一度だけ true を返す（ログ記録用。2026-11-13〜。BUG-62）。
// gap_s に途絶えていた秒数、yaw_kept に方位を保ったか（ヨーが決まっていなかったときは false）。
// 方位を保ったときは、GNSS が戻ったら航跡と比べ、その結果は attitude_take_bigtilt_yaw_check で出る。
bool attitude_take_imu_gap_event(float &gap_s, bool &yaw_kept);
// ジャイロの飽和（ESKF_GYRO_SAT_DPS 以上）のひとまとまりが終わった瞬間に一度だけ true を返す（ログ記録用。2026-11-27〜）。
// secs に最初から最後の飽和までの秒数、samples に飽和したサンプル数、yaw_dropped に方位を捨てたか
// （始まったときにヨーが決まっていなかったら false）。方位は次の発進で入れ直す（YAW INIT の行が出る）。
bool attitude_take_gyro_sat_event(float &secs, uint32_t &samples, bool &yaw_dropped);
// ---- 静止で覚えたジャイロのゼロ点の保存（SD の gyro_bias.txt。2026-11-18〜。settings.h の ESKF_BIAS_CONFIRM_DIFF_RADS）----
// 起動時に SD の記録（前回の起動で確かめた値。センサー軸 [rad/s]）を渡す。覚えた値をこれと比べて確かめる。
void attitude_set_bias_ref(const float b[3]);
// 「加速中」になった瞬間に、門が開くまでに寄せた分を取り消したら一度だけ true（ログ用。settings.h の ESKF_ACCEL_UNDO_US）。
// deg に取り消した傾き [度]、why に 0 = 加速度計 / 1 = GNSS の速さ。
bool attitude_take_accel_undo_event(float &deg, uint8_t &why);
// 確かめたゼロ点を SD へ書くときに一度だけ true（b にセンサー軸 [rad/s]）。この起動で最初に確かめたときと、
// ESKF_BIAS_SAVE_DIFF_RADS 以上変わって ESKF_BIAS_SAVE_MIN_US たったとき。
bool attitude_take_bias_to_save(float b[3]);
// ログ用: この起動で最初に確かめたときと、前回の値と食い違ったときに一度だけ true。
// how: 0 = 前回の値と一致 / 1 = 続けて 2 つの窓が一致 / 2 = 前回の値と食い違い（覚えた扱いにしない）。
// b_dps に覚えた値 [deg/s]、diff_dps に比べた相手との差の最大 [deg/s]。
bool attitude_take_bias_event(uint8_t &how, float b_dps[3], float &diff_dps);

// ---- 機体ゼロ点（マウント基準）の較正 ----
// 「いま機体のピッチは target_pitch_deg である」と申告して、その値になるよう
// オフセットを決める。ロールは常に 0 とみなす（運用上、傾いた状態では較正しない）。
//
//   オフセット = 現在の生の測定値 - target_pitch_deg
//
// 本番プラットホームのように傾いた場所（-3.5 度）でも、そこで -3.5 を申告すれば
// 正しく較正できる。充電などでマウントを外して付け直したあと、
// 期待と違う値が出たときにその場で直せるようにするための機能。
//
// ※ 地上でのみ実行すること。飛行中に呼ぶと傾いた姿勢を基準として焼き付けてしまい、
//   バンク角警告が機能しなくなる（呼び出し側で対地速度による地上判定を必ず入れる）。
// target_roll_deg は通常 0。横風でウィングロー保持のまま較正せざるを得ないときだけ
// 実際の値を申告する（申告を誤るとバンク警報の基準が黙ってずれるので注意）。
void attitude_calibrate_to(float target_pitch_deg, float target_roll_deg);
// APPLY の予約。スイッチを押す力でデバイスが傾くため、すぐには実行せず
// ESKF_APPLY_DELAY_US だけ待ってから attitude_on_gyro() の中で実行する。
void attitude_request_calibrate(float target_pitch_deg, float target_roll_deg);
bool attitude_calib_pending();               // 予約中か（画面表示用）
// 待ち時間を先送りする。ボタンを押している間これを呼び続けると、実際の実行は
// 「指を離してから ESKF_APPLY_DELAY_US 後」になる。押している間はまだ傾いているため。
void attitude_hold_calibrate();
// 実行が完了した瞬間に一度だけ true を返す（保存と音声の合図用）。
bool attitude_take_calib_done();
void attitude_get_level_offset(float &roll_deg, float &pitch_deg);
void attitude_set_level_offset(float roll_deg, float pitch_deg);  // SD 設定からの復元用

// ---- 較正した日（JST の YYYYMMDD、0 = 不明）----
// 電源が切れている間にマウントから外されると OFF_MOUNT 判定が働かない
// （ESKF が回っていないため）。その穴を埋めるための、日付だけの弱い手がかり。
// 「日付をまたいだ＝一度持ち帰った可能性がある」として設定画面に注意を出すのに使う。
// 断定はしない。付けっぱなしで日をまたぐこともあるため。
// ---- 対気速度モデルの設計重量での係数、重量比、表示上下限 ----
// 既定値は settings.h、実際の値は SD の settings.txt から上書きできる。
// 機体・重量・重心で変わるので、機体ごとに SD 側で設定する運用を想定している。
float attitude_get_airspeed_v0();
void  attitude_set_airspeed_v0(float mps);   // V0 [m/s]
float attitude_get_airspeed_k();
void  attitude_set_airspeed_k(float deg);    // K [度]
float attitude_get_airspeed_weight_kg();
void  attitude_set_airspeed_weight_kg(float kg); // 飛行時総重量 [kg]
float attitude_get_airspeed_min();
void  attitude_set_airspeed_min(float mps);  // 推定の下限 [m/s]
float attitude_get_airspeed_max();
void  attitude_set_airspeed_max(float mps);  // 推定の上限 [m/s]

uint32_t attitude_get_calib_date();
void     attitude_set_calib_date(uint32_t yyyymmdd);   // APPLY 直後と SD 復元から呼ぶ
bool     attitude_calib_date_stale(uint32_t today_jst);
int32_t  attitude_get_calib_time();                    // 較正した時刻（JST の HHMM）。-1 = 不明。表示だけに使う
void     attitude_set_calib_time(int32_t hhmm);        // APPLY 直後と SD 復元から呼ぶ（2026-11-27〜）

// ---- 較正時に申告するピッチ角（画面の SET PITCH 行の値）----
// 次に較正するときの目標値。SD に保存して次回起動でも同じ値から始められるようにする。
float attitude_get_pitch_target();
void  attitude_set_pitch_target(float deg);
// ---- 較正時に申告するロール角（画面の SET ROLL 行の値）----
float attitude_get_roll_target();
void  attitude_set_roll_target(float deg);
void  attitude_cycle_roll_target();

// ---- マウントから外された状態 ----
// いまこの瞬間マウントから外れた姿勢か。**ラッチしない**（attitude_needs_apply とは別物）。
// 充電中の警告抑制に使う（GPS_TFT_map.ino の warn_muted_off_mount）。
bool attitude_is_off_mount();

// ロールかピッチが OFF_MOUNT_DEG を超えると「手に持って外した」とみなして true になり、
// APPLY するまで戻らない。SD に保存して起動をまたいで保持する。
bool  attitude_needs_apply();
void  attitude_set_needs_apply(bool on);   // SD 設定からの復元用
// 目標値を 1 段進める（範囲の端まで行ったら先頭へ戻る）
void  attitude_cycle_pitch_target();

#endif // ATTITUDE_H
