// ============================================================
// File    : ias.cpp
// Project : PONS v7 (Pilot Oriented Navigation System for HPA)
// Role    : 推定 IAS*（対気速度）の表示の判断。ヘッダー右の大きい枠に何を出すかを、
//           設定・地上と飛行中・表示の供給元から決める（ias.h）。仕様は docs/pons_tas.md。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/12/16
// ============================================================
//
// ★ 供給元は 4 つ（CLAUDE.md「表示の供給元は 3 系統ある」＋デモ）:
//   ・実センサー: 自機の平均ピッチ・推定 IAS*・設定。地上か飛行中かは自機の対地速度から。
//   ・無線ミラー: 送信機の平均ピッチ・推定 IAS*・設定（無線で受けた値とビット）。
//     **地上か飛行中かは受信機がミラーされた対地速度から同じ関数で計算する**
//     （link_proto.h「受信側で再計算できるものは載せない」。計算を 1 本にしておけば送信側とずれない）。
//     推定 IAS* は受信機の係数で計算し直さない（受信機は送信機の V0・K を知らない）。
//   ・リプレイ: 記録された hdr 列と tas_mps 列をそのまま出す（いまの V0・K で計算し直さない。
//     あとで係数を直すと過去の飛行の数字が変わってしまうため）。列の無い古い CSV は今までどおり。
//   ・デモ: GNSS の値だけ差し替わり、姿勢は実センサー。対地速度が出るので飛行中の判定が通り、
//     机の上で IAS* の箱を確かめられる。
//
#include "ias.h"
#include "settings.h"
#include "attitude.h"
#include "gnss.h"
#include "imu.h"
#include "link.h"
#include "mysd.h"
#include "airdata.h"         // get_airdata_ok()・get_airdata_pressure_raw()（風の推定の気圧補正）
#include "src/air_density.h" // 表の気温と IAS* → TAS の係数（副作用なし）
#include <math.h>

static volatile bool s_setting = IAS_HEADER_DEFAULT != 0;   // Core1（SD）と Core0（設定画面）から変更

void ias_setting_set(bool ias) { s_setting = ias; }
bool ias_setting_get()         { return s_setting; }

// ============================================================
//  地上と飛行中
// ============================================================
// 供給元が変わったら数え直す。ボートの受信機がミラーを始めた瞬間に、それまでの
// 「ボート自身の対地速度」で数えた状態を機体の話として持ち込まないため。
enum IasSrc : uint8_t { SRC_SENSOR, SRC_MIRROR, SRC_REPLAY, SRC_DEMO };
static IasSrc   s_src      = SRC_SENSOR;
static bool     s_airborne = false;
static bool     s_runOn    = false;   // 切り替えの条件が続いているか
static uint32_t s_runMs    = 0;       // 続き始めた時刻
// 地上のまま、飛び出す側の条件（対地速度 IAS_AIR_GS_MPS 以上）が成り立っているか（2026-11-14〜）。
// GROUND の札だけはこれで先に外す（線は IAS_SWITCH_HOLD_MS 待ってから外す）。ias_leaving_ground()
static bool     s_leaving  = false;
// リプレイ中の札の残り秒数のための時計（2026-11-22）。リプレイは s_runMs を数えないので、
// 再生速度を掛けた仮想時間で「飛び出す側の条件が続き始めてから」を測る。
static uint32_t s_repClock = 0;       // 仮想経過時間 [ms]
static uint32_t s_repTick  = 0;       // 前回進めた millis()
static uint32_t s_repRunMs = 0;       // 続き始めた仮想時刻

static IasSrc current_src() {
  if (link_mirror_active()) return SRC_MIRROR;
  if (getReplayMode())      return SRC_REPLAY;
  if (is_demo_active())     return SRC_DEMO;
  return SRC_SENSOR;
}

void ias_tick() {
  const IasSrc src = current_src();
  if (src != s_src) {
    s_src = src;
    s_airborne = false;
    s_runOn = false;
    s_leaving = false;
  }
  // ★ GNSS が無いあいだは数えない（対地速度 0 を「止まった」と読まない）。
  //   飛行中に測位が切れても地上の横線に戻さず、いまの状態を保つ。
  //   衛星数が分からないとき（ミラーを始めた直後で回転枠 3 をまだ受けていない）も同じ。
  const int ns = get_gnss_numsat();
  const bool gs_ok = !(ns == 0 || ns == GNSS_NUMSAT_UNKNOWN);
  const float gs = gs_ok ? (float)get_gnss_mps() : 0.0f;
  // リプレイは記録された hdr をそのまま出すので、札を外すかだけを再生中の対地速度から決める
  if (src == SRC_REPLAY) {
    const uint32_t t = millis();
    if (s_repTick != 0 && !replay_is_paused()) s_repClock += (t - s_repTick) * (uint32_t)get_replay_speed();
    s_repTick = t;
    const bool lv = gs_ok && gs >= IAS_AIR_GS_MPS;
    if (lv && !s_leaving) s_repRunMs = s_repClock;
    s_leaving = lv;
    return;
  }
  s_repTick = 0;
  if (!gs_ok || (src == SRC_SENSOR && !gnss_own_fix_fresh()) ||
      (src == SRC_MIRROR && gnss_shown_no_fix())) {
    s_runOn = false;
    s_leaving = false;
    return;
  }

  // いまの状態から抜ける条件が成り立っているか
  const bool toward = s_airborne ? (gs < IAS_GND_GS_MPS) : (gs >= IAS_AIR_GS_MPS);
  const uint32_t hold_ms = s_airborne ? IAS_LAND_HOLD_MS : IAS_SWITCH_HOLD_MS;
  // 実測値はサンプル間の時間で判定する。最後の速度を表示している間に
  // ループだけで離陸・着地が成立するのを防ぐ。デモは毎周回速度を生成する。
  const uint32_t now = src == SRC_SENSOR ? get_gnss_fix_millis()
                     : src == SRC_MIRROR ? link_last_rx_ms() : millis();
  if (!toward) { s_runOn = false; s_leaving = false; return; }
  if (!s_runOn) { s_runOn = true; s_runMs = now; s_leaving = !s_airborne; return; }
  if (now - s_runMs >= hold_ms) {
    s_airborne = !s_airborne;
    s_runOn = false;
  }
  s_leaving = !s_airborne && s_runOn;
}

bool ias_leaving_ground() { return s_leaving; }

// ============================================================
//  風の推定の気温・気圧補正（1.23〜。docs/pons_wind_airtemp_plan.md §3）
// ============================================================
// ★ ここは読んで渡すだけ。計算と「おかしな値は 1.0」は src/air_density.h、受け取る側の範囲の確かめは attitude.cpp。
//   時刻が分かってから係数が入るまで最大 1 分遅れるが、風が出るのも直進が 10 秒たまってからなので困らない。
void wind_tas_factor_tick() {
  static bool     s_ran    = false;
  static uint32_t s_ms     = 0;
  static bool     s_logged = false;
  static uint32_t s_log_ms = 0;
  const uint32_t now = millis();
  if (s_ran && (uint32_t)(now - s_ms) < AIR_DENSITY_UPDATE_MS) return;
  s_ran = true;
  s_ms  = now;

  // 日付と時刻は同じ測位から取る（続けて読めば食い違わない。gnss.cpp の get_gnss_jst_hhmm()）
  const uint32_t ymd  = get_gnss_jst_yyyymmdd();
  const int      hhmm = get_gnss_jst_hhmm();
  const bool  p_ok = get_airdata_ok();
  const float p_raw = get_airdata_pressure_raw();
  float temp_c = NAN, press_hpa = AIR_PRESS_FALLBACK_HPA;
  const float f = airdens_wind_factor(ymd, hhmm, p_ok, p_raw, &temp_c, &press_hpa);
  attitude_set_wind_tas_factor(f);

  if (getReplayMode() || !(temp_c == temp_c)) return;   // リプレイ中・時刻が無いときは書かない
  if (s_logged && (uint32_t)(now - s_log_ms) < AIR_TEMP_LOG_INTERVAL_MS) return;
  s_logged = true;
  s_log_ms = now;
  enqueueTask(createLogSdfTask("AIR TEMP: %.1fC (normal %02lu-%02lu %02d:%02d JST) p=%.1fhPa %s tas/ias=%.4f",
                               temp_c, (unsigned long)(ymd / 100 % 100), (unsigned long)(ymd % 100),
                               hhmm / 100, hhmm % 100, press_hpa,
                               airdens_press_ok(p_ok, p_raw) ? "ms5611" : "fixed", f));
}

int ias_ground_wait_sec() {
  if (!s_leaving) return 0;
  const bool replay = (s_src == SRC_REPLAY);
  const uint32_t el = replay ? (s_repClock - s_repRunMs) : (millis() - s_runMs);
  if (el >= IAS_SWITCH_HOLD_MS) {
    // 実機・ミラー: ias_tick() のあと描画までの間に 10 秒を越えた。次の ias_tick() で線が外れるので 1 のまま。
    // リプレイ: 線を外すのは記録された hdr。記録のほうが遅い（当時は行の間で一瞬 IAS_AIR_GS_MPS を割って数え直した、2026-11-21 までの 3m/s で記録したログを 2m/s で再生した、など）と
    //   「WAIT 1s」のまま止まって見えるので、札を出さない（2026-11-14 までと同じ、線だけ）。
    return replay ? 0 : 1;
  }
  return (int)((IAS_SWITCH_HOLD_MS - el + 999UL) / 1000UL);   // 切り上げ（10 → … → 1）
}

// ============================================================
//  大きい枠
// ============================================================
// 自機の平均ピッチを出してよいか（いままでの header_shows_pitch() と同じ条件）。
static bool local_pavg_ok() {
  return get_imu_ok() && attitude_get_rpy_enabled() && attitude_pitch_avg_valid();
}

bool ias_local(float &mps, bool &clamped, float *alpha_deg) {
  if (!attitude_get_rpy_enabled()) return false;
  return attitude_get_ias(mps, clamped, alpha_deg);
}

bool ias_pitch_avg(float &avg) {
  if (link_mirror_active()) return link_get_pitch_avg(avg);
  if (getReplayMode())      return get_replay_pitch_avg(avg);
  if (!local_pavg_ok())     return false;
  avg = attitude_get_pitch_avg_deg();
  return true;
}

bool ias_header_alpha_avg(float &avg) {
  if (link_mirror_active()) return link_get_alpha_avg(avg);
  if (getReplayMode()) return get_replay_alpha_avg(avg);
  return attitude_get_alpha_avg(avg);
}

// 平均ピッチがある状態で IAS* を選んでいるときの箱。地上・WAIT の札を優先する。
static IasHdr ias_box(bool have, bool clamped) {
  if (!s_airborne) return HDR_IAS_GROUND;
  if (!have)       return HDR_IAS_UNAVAILABLE;
  if (clamped)     return HDR_IAS_CLAMP;
  return HDR_IAS;
}

IasHdr ias_header() {
  float a;
  if (link_mirror_active()) {
    if (!link_get_alpha_avg(a) && !link_get_pitch_avg(a)) return HDR_TT;
    // ★ ボートは自分の設定ではなく送信機の設定に従う（受信モードは送信機の画面を再現する）
    bool show_ias;
    if (!link_get_sender_header_ias(show_ias)) return HDR_TT;
    if (!show_ias) return HDR_ALPHA;
    float v; bool c = false;
    const bool have = link_get_ias(v, c);
    return ias_box(have, c);
  }
  if (getReplayMode()) {
    int h;
    if (get_replay_hdr(h) && h >= 0 && h < HDR_COUNT) {
      const IasHdr r = h == HDR_IAS_VS_LEGACY ? HDR_IAS : (IasHdr)h;
      // 地上と欠測は IAS* 列が空でも記録どおり表示する。
      float v;
      if ((r == HDR_IAS || r == HDR_IAS_CLAMP) && !get_replay_ias(v)) return HDR_TT;
      if (r == HDR_PAVG && !get_replay_pitch_avg(a)) return HDR_TT;
      return r;
    }
    // hdr 列の無い古い CSV: 今までどおり平均ピッチがあれば Pavg
    return get_replay_pitch_avg(a) ? HDR_PAVG : HDR_TT;
  }
  if (!local_pavg_ok()) return HDR_TT;
  if (!s_setting)       return HDR_ALPHA;
  float v; bool c = false;
  const bool have = attitude_get_ias(v, c);
  return ias_box(have, c);
}

float ias_header_value() {
  float v; bool c;
  if (link_mirror_active()) return link_get_ias(v, c) ? v : NAN;
  if (getReplayMode())      return get_replay_ias(v)  ? v : NAN;
  return attitude_get_ias(v, c) ? v : NAN;
}
