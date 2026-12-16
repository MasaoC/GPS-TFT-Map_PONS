// ============================================================
// File    : tools/attitude_test/wind_factor_test.cpp
// Project : PONS v7.1 / v7.2
// Role    : 風の推定の気温・気圧補正（1.23〜。docs/pons_wind_airtemp_plan.md §3.4）を公開 API 経由で検証する。
//           係数を渡さなければ 1.22 までと同じ風、0.95 なら対気速度の 5 % だけ機首方向にずれる、おかしな値は 1.0 と同じ。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/12/16
// ============================================================
#include "attitude.h"
#include <cmath>
#include <cstdio>

static const double G = 9.80665;

static void body_to_sensor(const double b[3], float out[3]) {
    out[0] = (float)-b[2];
    out[1] = (float)b[1];
    out[2] = (float)b[0];
}

static void feed_sample(uint32_t &t_us) {
    const double dt = 1.0 / (double)IMU_RATE_GYRO_HZ;
    const double body_a[3] = {0.0, 0.0, G};   // 水平（ピッチ 0）
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    float accel[3]; body_to_sensor(body_a, accel);
    t_us += (uint32_t)(dt * 1e6);
    test_set_us(t_us);
    attitude_on_accel(accel);
    attitude_set_vspeed(0.0f, true);
    attitude_on_gyro(gyro, t_us);
}

struct WindResult { bool ok; float we, wn, ias; };

// 北へ対地 8 m/s で 90 秒まっすぐ飛ばし、そのときの風（東・北成分）と推定 IAS* を返す。
// 風の平滑化（WIND_LPF_SEC = 10 秒）が満ちきるまで飛ばす（35 秒では 1 割足りない）。
// factor_set が false なら係数を渡さない（起動直後と同じ）。
static WindResult run(bool factor_set, float factor) {
    attitude_setup();
    attitude_set_wind_tas_factor(1.0f);          // 前の試験の値を消す（attitude_setup は係数を触らない）
    if (factor_set) attitude_set_wind_tas_factor(factor);
    uint32_t t = 0;
    for (int i = 0; i < 90 * IMU_RATE_GYRO_HZ; ++i) {
        feed_sample(t);
        if (i % (IMU_RATE_GYRO_HZ / 5) == 0) attitude_on_gnss_velocity(8.0f, 0.0f, 0.0f, 0.08f);
    }
    WindResult r{};
    float speed, dir; bool clamped;
    r.ok = attitude_get_wind(speed, dir) && attitude_get_ias(r.ias, clamped);
    const float d = dir * (float)M_PI / 180.0f;
    r.we = speed * sinf(d);
    r.wn = speed * cosf(d);
    return r;
}

int main() {
    bool ok = true;
    const WindResult base  = run(false, 1.0f);
    const WindResult one   = run(true, 1.0f);
    const WindResult f095  = run(true, 0.95f);
    const WindResult f_nan = run(true, NAN);
    const WindResult f_0   = run(true, 0.0f);
    const WindResult f_2   = run(true, 2.0f);

    const auto same = [](const WindResult &a, const WindResult &b) {
        return a.ok && b.ok && fabsf(a.we - b.we) < 1e-4f && fabsf(a.wn - b.wn) < 1e-4f;
    };
    // 0.95 では対気速度が 5 % 小さくなるので、風は「1.0 のとき + 0.05 × IAS*」だけ機首方向（北）へずれる。
    const float shift_n = f095.wn - one.wn;
    const float shift_e = f095.we - one.we;
    const float expect  = 0.05f * one.ias;
    const bool ok_shift = one.ok && f095.ok && fabsf(shift_n - expect) < 0.02f && fabsf(shift_e) < 0.02f;

    printf("Wind base (no factor): E %+.3f N %+.3f  IAS* %.3f\n", base.we, base.wn, base.ias);
    printf("Wind factor 0.95: shift E %+.3f N %+.3f (expected N %+.3f)\n", shift_e, shift_n, expect);
    printf("factor 1.0 = no factor: %d / NaN, 0, 2.0 = 1.0: %d %d %d / IAS* unchanged by factor: %d\n",
           same(base, one), same(f_nan, one), same(f_0, one), same(f_2, one),
           fabsf(f095.ias - one.ias) < 1e-6f);
    ok &= base.ok && same(base, one) && ok_shift;
    ok &= same(f_nan, one) && same(f_0, one) && same(f_2, one);
    ok &= fabsf(f095.ias - one.ias) < 1e-6f;          // IAS* そのものは係数で変わらない
    attitude_set_wind_tas_factor(NAN);
    ok &= attitude_get_wind_tas_factor() == 1.0f;     // 受け取る側でも 1.0 に戻す
    printf("結果: %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
