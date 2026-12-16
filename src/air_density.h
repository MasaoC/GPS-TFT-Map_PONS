// ============================================================
// File    : src/air_density.h
// Project : PONS v7.1 / v7.2 (Pilot Oriented Navigation System for HPA)
// Role    : 風の推定の気温・気圧補正の計算（1.23〜）。平年値の表と時刻から気温を出し、
//           MS5611 の気圧と合わせて「IAS* → TAS」の係数を返す。
//           ★ 副作用なし・Arduino にも GNSS にも MS5611 にも依存しない（tools/airdensity_test で PC から全部試す）。
//           呼ぶのは ias.cpp の wind_tas_factor_tick() だけ。定数は settings.h の「風の推定の気温・気圧補正」。
//           設計は docs/pons_wind_airtemp_plan.md。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/12/16
// ============================================================
#pragma once

#include <math.h>
#include <stdint.h>
#include "../settings.h"

static_assert(AIR_TEMP_MIN_HOUR >= 0.0f && AIR_TEMP_MIN_HOUR < AIR_TEMP_MAX_HOUR && AIR_TEMP_MAX_HOUR < 24.0f,
              "AIR_TEMP_MIN_HOUR < AIR_TEMP_MAX_HOUR（0〜24 時）にする");
static_assert(AIR_TAS_FACTOR_MIN < 1.0f && 1.0f < AIR_TAS_FACTOR_MAX, "係数の範囲は 1.0 を含める");

static const float AIRDENS_NORMAL_MAX_C[12] = AIR_TEMP_NORMAL_MAX_C;
static const float AIRDENS_NORMAL_MIN_C[12] = AIR_TEMP_NORMAL_MIN_C;

// 平年（365 日）の各月の始まり（1 月 1 日 0 時 = 0）と日数。
// ★ うるう年の分岐は作らない。2/29 は 2/28 と同じ日として扱う（差は 0.1 °C もない）。
static const int AIRDENS_MONTH_START[12] = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };
static const int AIRDENS_MONTH_DAYS[12]  = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

// 月のまん中（年の何日目 [日]。1 月は 15.5）
static inline float airdens_month_mid(int m0) {
  return (float)AIRDENS_MONTH_START[m0] + 0.5f * (float)AIRDENS_MONTH_DAYS[m0];
}

// 年の何日目 x [日]（0〜365）の日最高・日最低を、月のまん中どうしの直線補間で出す。
// 12 月のまん中より後と 1 月のまん中より前は、年をまたいで 12 月と 1 月をつなぐ。
static inline void airdens_normal_minmax(float x, float &tmax, float &tmin) {
  int a = 11, b = 0;                       // 区間の両端の月（0 始まり）
  float xa = airdens_month_mid(11) - 365.0f, xb = airdens_month_mid(0);
  if (x >= airdens_month_mid(11)) {
    xa = airdens_month_mid(11); xb = airdens_month_mid(0) + 365.0f;
  } else if (x >= airdens_month_mid(0)) {
    for (int i = 0; i < 11; i++) {
      if (x < airdens_month_mid(i + 1)) { a = i; b = i + 1; break; }
    }
    xa = airdens_month_mid(a); xb = airdens_month_mid(b);
  }
  const float f = (x - xa) / (xb - xa);
  tmax = AIRDENS_NORMAL_MAX_C[a] + f * (AIRDENS_NORMAL_MAX_C[b] - AIRDENS_NORMAL_MAX_C[a]);
  tmin = AIRDENS_NORMAL_MIN_C[a] + f * (AIRDENS_NORMAL_MIN_C[b] - AIRDENS_NORMAL_MIN_C[a]);
}

// 表の気温 [°C]。month 1〜12、day 1〜その月の日数（2/29 も可）、hour_jst 0 以上 24 未満。範囲外は NaN。
// 日最低を AIR_TEMP_MIN_HOUR、日最高を AIR_TEMP_MAX_HOUR に置き、間を半周期の余弦でつなぐ。
// 夜（日最高のあと翌朝の日最低まで）も、その時刻の日最高・日最低で下りの余弦を描く。
static inline float airdens_normal_temp_c(int month, int day, float hour_jst) {
  if (month < 1 || month > 12) return NAN;
  const int m0 = month - 1;
  const int dmax = (month == 2) ? 29 : AIRDENS_MONTH_DAYS[m0];
  if (day < 1 || day > dmax) return NAN;
  if (!(hour_jst >= 0.0f && hour_jst < 24.0f)) return NAN;   // NaN もここで弾く
  if (month == 2 && day == 29) day = 28;
  const float x = (float)AIRDENS_MONTH_START[m0] + (float)(day - 1) + hour_jst / 24.0f;
  float tmax, tmin;
  airdens_normal_minmax(x, tmax, tmin);

  const float rise = AIR_TEMP_MAX_HOUR - AIR_TEMP_MIN_HOUR;   // 上りの時間（10 時間）
  const float fall = 24.0f - rise;                            // 下りの時間（14 時間）
  float c;   // 0 = 日最低、1 = 日最高
  if (hour_jst >= AIR_TEMP_MIN_HOUR && hour_jst <= AIR_TEMP_MAX_HOUR) {
    c = 0.5f * (1.0f - cosf((float)M_PI * (hour_jst - AIR_TEMP_MIN_HOUR) / rise));
  } else {
    const float h = (hour_jst > AIR_TEMP_MAX_HOUR) ? hour_jst : hour_jst + 24.0f;
    c = 0.5f * (1.0f + cosf((float)M_PI * (h - AIR_TEMP_MAX_HOUR) / fall));
  }
  return tmin + (tmax - tmin) * c;
}

// MS5611 の気圧を使ってよいか（読めていて、AIR_PRESS_VALID_MIN_HPA〜MAX の中）。NaN は false。
static inline bool airdens_press_ok(bool sensor_ok, float p_hpa) {
  return sensor_ok && p_hpa >= AIR_PRESS_VALID_MIN_HPA && p_hpa <= AIR_PRESS_VALID_MAX_HPA;
}

// 使う気圧 [hPa]。使えなければ AIR_PRESS_FALLBACK_HPA。
static inline float airdens_press_hpa(bool sensor_ok, float p_hpa) {
  return airdens_press_ok(sensor_ok, p_hpa) ? p_hpa : AIR_PRESS_FALLBACK_HPA;
}

// TAS / IAS*。√((T + 273.15) / (35 + 273.15) × 1013.25 / p)。計算できない値（NaN・絶対零度以下・気圧 0 以下）は NaN。
static inline float airdens_tas_factor(float temp_c, float press_hpa) {
  const float tk = temp_c + 273.15f;
  if (!(tk > 0.0f) || !(press_hpa > 0.0f)) return NAN;
  return sqrtf(tk / (AIRSPEED_REF_TEMP_C + 273.15f) * AIRSPEED_REF_PRESS_HPA / press_hpa);
}

// 風の推定に掛ける係数。jst_yyyymmdd・jst_hhmm は get_gnss_jst_yyyymmdd()・get_gnss_jst_hhmm() の戻り値をそのまま渡す。
// ★ 時刻が無い（0 / -1）・おかしい・係数が AIR_TAS_FACTOR_MIN〜MAX の外なら **1.0（＝補正しない）**。
// temp_c に使った気温（時刻が無ければ NaN）、press_hpa に使った気圧を返す（log.txt 用）。
static inline float airdens_wind_factor(uint32_t jst_yyyymmdd, int jst_hhmm, bool sensor_ok, float sensor_p_hpa,
                                        float *temp_c, float *press_hpa) {
  const float p = airdens_press_hpa(sensor_ok, sensor_p_hpa);
  if (press_hpa) *press_hpa = p;
  if (temp_c) *temp_c = NAN;
  if (jst_yyyymmdd == 0 || jst_hhmm < 0) return 1.0f;
  const int month = (int)(jst_yyyymmdd / 100 % 100);
  const int day   = (int)(jst_yyyymmdd % 100);
  const int hh = jst_hhmm / 100, mm = jst_hhmm % 100;
  if (hh > 23 || mm > 59) return 1.0f;
  const float t = airdens_normal_temp_c(month, day, (float)hh + (float)mm / 60.0f);
  if (!(t == t)) return 1.0f;              // NaN（月・日がおかしい）
  if (temp_c) *temp_c = t;
  const float f = airdens_tas_factor(t, p);
  if (!(f >= AIR_TAS_FACTOR_MIN && f <= AIR_TAS_FACTOR_MAX)) return 1.0f;   // NaN もここで 1.0
  return f;
}
