// ============================================================
// File    : tools/airdensity_test/main.cpp
// Project : PONS v7.1 / v7.2
// Role    : src/air_density.h の試験（docs/pons_wind_airtemp_plan.md §3.4）。
//           表の気温・1 日の曲線のつながり・気圧の選び方・係数・「おかしな値は 1.0」を確かめる。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/12/16
// ============================================================
#include "../../src/air_density.h"
#include <cstdio>
#include <cmath>

static int g_fail = 0;
static void check(bool ok, const char *what) {
  printf("  [%s] %s\n", ok ? "OK" : "NG", what);
  if (!ok) g_fail++;
}
static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

int main() {
  const float MX[12] = AIR_TEMP_NORMAL_MAX_C;
  const float MN[12] = AIR_TEMP_NORMAL_MIN_C;
  // 1) 月のまん中の日（年の何日目）で、補間した日最高・日最低が表の値そのもの
  bool ok_mid = true;
  for (int m0 = 0; m0 < 12; m0++) {
    float tx, tn;
    airdens_normal_minmax(airdens_month_mid(m0), tx, tn);
    if (!near(tx, MX[m0], 1e-4f) || !near(tn, MN[m0], 1e-4f)) {
      printf("    %2d 月: 日最高 %.3f（表 %.1f）日最低 %.3f（表 %.1f）\n", m0 + 1, tx, MX[m0], tn, MN[m0]);
      ok_mid = false;
    }
  }
  check(ok_mid, "月のまん中の日に、表の日最高・日最低がそのまま出る");
  //    1 日の曲線: 5 時はその時刻の日最低、15 時は日最高（7/26 と 1/15 で）
  {
    bool ok_curve = true;
    const int md[2][2] = { { 7, 26 }, { 1, 15 } };
    for (auto &v : md) {
      const int m0 = v[0] - 1;
      float tx5, tn5, tx15, tn15;
      airdens_normal_minmax((float)AIRDENS_MONTH_START[m0] + (v[1] - 1) + AIR_TEMP_MIN_HOUR / 24.0f, tx5, tn5);
      airdens_normal_minmax((float)AIRDENS_MONTH_START[m0] + (v[1] - 1) + AIR_TEMP_MAX_HOUR / 24.0f, tx15, tn15);
      ok_curve &= near(airdens_normal_temp_c(v[0], v[1], AIR_TEMP_MIN_HOUR), tn5, 1e-4f);
      ok_curve &= near(airdens_normal_temp_c(v[0], v[1], AIR_TEMP_MAX_HOUR), tx15, 1e-4f);
    }
    check(ok_curve, "5 時がその時刻の日最低、15 時が日最高");
  }

  // 2) つながり: 年をまたぐ・5 時と 15 時の前後・1 分刻みで 1 日中・1 年中
  check(near(airdens_normal_temp_c(12, 31, 23.0f + 59.0f / 60.0f), airdens_normal_temp_c(1, 1, 0.0f), 0.1f),
        "12/31 23:59 と 1/1 0:00 が 0.1 °C 以内");
  const float h1 = 1.0f / 60.0f;
  check(near(airdens_normal_temp_c(7, 26, 5.0f - h1), airdens_normal_temp_c(7, 26, 5.0f), 0.1f) &&
        near(airdens_normal_temp_c(7, 26, 5.0f + h1), airdens_normal_temp_c(7, 26, 5.0f), 0.1f),
        "4:59・5:00・5:01 が 0.1 °C 以内");
  check(near(airdens_normal_temp_c(7, 26, 15.0f - h1), airdens_normal_temp_c(7, 26, 15.0f), 0.1f) &&
        near(airdens_normal_temp_c(7, 26, 15.0f + h1), airdens_normal_temp_c(7, 26, 15.0f), 0.1f),
        "14:59・15:00・15:01 が 0.1 °C 以内");
  {
    float maxjump = 0.0f, prev = NAN;
    const int days[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    for (int m = 1; m <= 12; m++)
      for (int d = 1; d <= days[m - 1]; d++)
        for (int mi = 0; mi < 24 * 60; mi++) {
          const float t = airdens_normal_temp_c(m, d, mi / 60.0f);
          if (prev == prev && std::fabs(t - prev) > maxjump) maxjump = std::fabs(t - prev);
          prev = t;
        }
    const float wrap = std::fabs(airdens_normal_temp_c(1, 1, 0.0f) - prev);
    printf("    1 分ごとの最大の変化 %.3f °C（年をまたぐ所 %.3f °C）\n", maxjump, wrap);
    check(maxjump < 0.1f && wrap < 0.1f, "1 年中 1 分ごとに 0.1 °C 以上飛ばない");
  }
  const float f28 = airdens_normal_temp_c(2, 28, 12.0f), f29 = airdens_normal_temp_c(2, 29, 12.0f);
  const float m01 = airdens_normal_temp_c(3, 1, 12.0f);
  check(f29 == f29 && f28 <= f29 && f29 <= m01, "2/29 は 2/28 と 3/1 の間");

  // 3) 設計書 §2.2 の例と合う（±0.05 °C）
  check(near(airdens_normal_temp_c(7, 26, 8.0f), 24.8f, 0.05f), "7/26 8 時 = 24.8 °C");
  check(near(airdens_normal_temp_c(7, 26, 12.0f), 29.3f, 0.05f), "7/26 12 時 = 29.3 °C");
  check(near(airdens_normal_temp_c(7, 26, 14.0f), 30.6f, 0.05f), "7/26 14 時 = 30.6 °C");
  check(near(airdens_normal_temp_c(3, 15, 10.0f), 7.4f, 0.05f), "3/15 10 時 = 7.4 °C");
  check(near(airdens_normal_temp_c(11, 20, 10.0f), 11.0f, 0.05f), "11/20 10 時 = 11.0 °C");
  check(near(airdens_normal_temp_c(1, 15, 10.0f), 4.1f, 0.05f), "1/15 10 時 = 4.1 °C");

  // 4) 範囲外は NaN
  const float bad[] = { airdens_normal_temp_c(0, 1, 0.0f), airdens_normal_temp_c(13, 1, 0.0f),
                        airdens_normal_temp_c(4, 31, 0.0f), airdens_normal_temp_c(2, 30, 0.0f),
                        airdens_normal_temp_c(1, 0, 0.0f), airdens_normal_temp_c(1, 1, -0.1f),
                        airdens_normal_temp_c(1, 1, 24.0f), airdens_normal_temp_c(1, 1, NAN) };
  bool all_nan = true;
  for (float v : bad) all_nan &= !(v == v);
  check(all_nan, "月 0・13、4/31、2/30、日 0、時刻 -0.1・24・NaN は NaN");

  // 5) 気圧の選び方
  check(airdens_press_hpa(true, 1000.0f) == 1000.0f, "MS5611 が 1000 hPa ならそのまま");
  check(airdens_press_hpa(false, 1000.0f) == AIR_PRESS_FALLBACK_HPA &&
        airdens_press_hpa(true, NAN) == AIR_PRESS_FALLBACK_HPA &&
        airdens_press_hpa(true, 849.0f) == AIR_PRESS_FALLBACK_HPA &&
        airdens_press_hpa(true, 1101.0f) == AIR_PRESS_FALLBACK_HPA,
        "読めない・NaN・849・1101 hPa は 1003 hPa");

  // 6) 係数（設計書の値）
  check(near(airdens_tas_factor(35.0f, 1013.25f), 1.0f, 1e-5f), "35 °C・1013.25 hPa で 1.0000");
  check(near(airdens_tas_factor(5.0f, 1030.0f), 0.9423f, 1e-4f), "5 °C・1030 hPa で 0.9423");
  check(near(airdens_tas_factor(28.4f, 999.7f), 0.9959f, 1e-4f), "28.4 °C・999.7 hPa で 0.9959");
  check(near(airdens_tas_factor(24.8f, 999.7f), 0.9900f, 1e-4f), "24.8 °C・999.7 hPa で 0.9900（log.txt の例）");
  check(!(airdens_tas_factor(NAN, 1000.0f) == airdens_tas_factor(NAN, 1000.0f)) &&
        !(airdens_tas_factor(15.0f, 0.0f) == airdens_tas_factor(15.0f, 0.0f)) &&
        !(airdens_tas_factor(-300.0f, 1000.0f) == airdens_tas_factor(-300.0f, 1000.0f)),
        "NaN・気圧 0・絶対零度以下は NaN");

  // 7) 風の係数（時刻・気圧・おかしな値）
  float t = 0.0f, p = 0.0f;
  check(airdens_wind_factor(0, 800, true, 1000.0f, &t, &p) == 1.0f && !(t == t) && p == 1000.0f,
        "日付が無い（0）なら 1.0・気温 NaN");
  check(airdens_wind_factor(20260726, -1, true, 1000.0f, &t, &p) == 1.0f && !(t == t), "時刻が無い（-1）なら 1.0");
  check(airdens_wind_factor(20260726, 2460, true, 1000.0f, &t, &p) == 1.0f &&
        airdens_wind_factor(20260726, 1260, true, 1000.0f, &t, &p) == 1.0f &&
        airdens_wind_factor(20261326, 800, true, 1000.0f, &t, &p) == 1.0f &&
        airdens_wind_factor(20260732, 800, true, 1000.0f, &t, &p) == 1.0f,
        "24 時・60 分・13 月・32 日は 1.0");
  const float fw = airdens_wind_factor(20260726, 800, true, 999.7f, &t, &p);
  check(near(t, 24.8f, 0.05f) && p == 999.7f && near(fw, 0.9900f, 2e-4f), "7/26 8:00・999.7 hPa で 24.8 °C・0.9900");
  const float fx = airdens_wind_factor(20260726, 800, false, 999.7f, &t, &p);
  check(p == AIR_PRESS_FALLBACK_HPA && near(fx, airdens_tas_factor(t, AIR_PRESS_FALLBACK_HPA), 1e-6f),
        "MS5611 が使えなければ 1003 hPa で出す");
  check(airdens_wind_factor(20260115, 1000, true, 1030.0f, nullptr, nullptr) > 0.9f, "出力先が nullptr でも動く");

  printf("%s（NG %d 件）\n", g_fail ? "FAIL" : "PASS", g_fail);
  return g_fail ? 1 : 0;
}
