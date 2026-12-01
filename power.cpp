// ============================================================
// File    : power.cpp
// Project : PONS v7 (Pilot Oriented Navigation System for HPA)
// Role    : 電源まわり。USB 判定と、電源経路の異常（充電 IC の故障）の検出と警報、
//           高温での充電の警告、過放電（3.0V 未満）の本体フラッシュ記録と充電禁止ロック。
//           v7.1 では「SW を OFF にしたまま USB で充電している」の検出と読み上げも。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/11/11
// ============================================================
//
// ■ 何を見張るか（docs/pons_power.md）
//   2026-10-15、v7 の充電 IC が電池につながったまま内部で壊れ、
//   電池 → 充電 IC → VBUS → D3 → VSYS と回って SW で切れず、画面は「USB」になった。
//   本物の USB なら電圧は 4.3V 以上あるので、「USB に見えるのに電圧が低い」が
//   続いたら異常として、画面・音・ログ・無線で知らせる。判定値は settings.h。
//
// ■ SW を OFF にしたまま USB で充電している（v7.1 のみ）
//   v7.1 は充電 IC が SW（ロードスイッチ Q3/Q4）の後ろにあるので、SW OFF のままだと電池は
//   充電されない。本体は USB で起動し、充電 LED も点かないので見た目では分からない。SW4 の OFF 側の
//   接点が GPIO40 を GND に落とすので、「本体が動いているのに GPIO40 ≒ 0V」で分かる。
//   地図に注意を出し、1 度だけ読み上げる。
//
// ■ 高温での充電（v7・v7.1 とも）
//   電池の仕様は「充電 0〜45°C」。MCP73831 には温度を入れる端子が無く、夏の車内や日なたでも
//   充電を続ける。USB がつながっている間に MS5611（本体基板）の温度が CHARGE_HOT_C を
//   超え続けたら、地図に出して読み上げる。止める手段（充電 IC の PROG を切る GPIO）は無いので、
//   USB を抜いてもらう。
//
// ■ 過放電（3.0V 未満）の記録と充電禁止ロック（v7・v7.1 とも）
//   LiPo 電池が一度でも 3.0V 未満に入ると負極銅箔の溶出が進み、次回の USB 充電時に内部微小短絡・
//   発火に至る危険がある。ソフトから充電 IC を止める手段は無く、SW を入れたまま USB を挿せば
//   充電が始まるため、本体フラッシュ（EEPROM 領域）にラッチして次回起動以降に全画面で警告する。
//   - フライト中（電池単体で動作中）に 3.0V を割ったその場では新しい警告も音も出さず、電池を
//     使い切るまで航法を続けさせる（1 回だけ Core1 経由でフラッシュへラッチを記録する）。
//   - 次回以降の起動時は、電池単体なら警告画面＋警告トーン・音声の後にボタン操作でナビ画面へ
//     進めるが、USB 接続時はボタンで抜けられない完全ロックとし、30 秒おきに警告トーン＋音声を鳴らす。
//   - 電池単体で起動警告を抜けた後や、同一セッションで 3.0V を割った後に USB を挿された場合も、
//     BATT_LATCH_USB_HOLD_MS 継続で即座に完全ロック画面へ入る。
//   - SD ルートに batt_unlock.txt を置いて起動すると Core1 の setup_sd() がラッチを解除し、
//     消し忘れ防止のためファイルを自動削除する。
//
// ★ 警報はここ（loop() の最上位）で鳴らす。描画は display_tft.cpp が
//   power_fault_active() 等を見て描く（CLAUDE.md「警報を描画関数の中に書かない」）。
#include "power.h"
#include "settings.h"
#include "mysd.h"
#include "display_tft.h"  // get_input_voltage()
#include "gnss.h"         // gnss_get_own_fix()・get_gnss_date/time()・utcToJst()・リプレイ／デモ中か
#include "link.h"         // link_mirror_active()
#include "airdata.h"      // get_airdata_temperature()（高温での充電）
#include "lora_link/link_proto.h"  // link_crc16()
#include "rtc_backup.h"   // GNSS のバックアップ電池の推定（power_tick から回す・充電ポップアップの 2 行目）
#include <EEPROM.h>
#include <stddef.h>
#include <string.h>

#define POWER_SAMPLE_MS 250UL

static bool     s_fault       = false;
static uint32_t s_cond_since  = 0;     // 異常の条件が成り立ち始めた時刻（0 = 成り立っていない）
static uint32_t s_last_alert  = 0;
static uint32_t s_last_sample = 0;
// USB 物理通電開始時刻 [ms]（SW OFF/ON でも維持。0 = USB なし）。
// ★ power_tick() で更新するので、それより前（ここ）で宣言する。
static uint32_t s_usb_connected_ms = 0;
// 充電ポップアップをミラー中に短押しで消した（USB を抜くまで出さない。power_charge_popup_dismiss()。2026-11-23〜）
static bool     s_chg_popup_mirror_dismissed = false;
static uint32_t s_usb_absent_since           = 0;   // USB が無くなった時刻（上を戻すのは CHG_POPUP_REARM_USB_OFF_MS 続いてから）
static float    s_volt        = 0.0f;  // VBUS（生の平均。ピーク追跡は通さない）
static float    s_batt_v      = 0.0f;  // GPIO40（BATPWR）の生の平均。SW OFF なら SW4 が GND に落とすので 0V
static bool     s_swoff       = false; // SW OFF のまま USB（CHARGE_SW_OFF_HOLD_MS 続いて確定）
static uint32_t s_swoff_since = 0;
static bool     s_swoff_said  = false; // この回の SW OFF をもう読み上げたか
static bool     s_replug      = false; // USB のまま SW が入った。USB を挿し直すまで充電しないことがある（sw_off_tick()。2026-11-25〜）
static bool     s_moving       = false;
static uint32_t s_moving_since = 0;    // 静止中に移動条件を満たし始めた時刻（0 = 未達）
static uint32_t s_still_since  = 0;    // 移動中に止まり始めた時刻（0 = まだ止まっていない）
static bool     s_hot         = false; // 高温での充電（CHARGE_HOT_HOLD_MS 続いて確定）
static uint32_t s_hot_since   = 0;
static uint32_t s_hot_alert   = 0;
static float    s_hot_temp    = 0.0f;  // 判定に使った温度 [°C]（表示・ログ用）

// ---- 過放電（3.0V 未満）ラッチ状態 ----
// ★ s_latch_rec の読み書きは taskQueueMutex で短時間（構造体 32B のコピーのみ）保護する。
//   EEPROM.commit() は内部で rp2040.idleOtherCore() を呼ぶため、**ミューテックスを持ったまま
//   EEPROM.put / commit を絶対に呼ばないこと**（Core0 が enqueueTask で同じミューテックスを
//   待っているとデッドロックする）。
static BattLatchRecord s_latch_rec        = {};
static volatile bool   s_latch_ready      = false;  // Core1 の初期読込完了
static volatile bool   s_boot_latched     = false;  // 起動時点でラッチされていたか
static volatile bool   s_runtime_latched  = false;  // 今回の起動中に 3.0V 未満が確定したか
static volatile bool   s_commit_pending   = false;  // Core1 のフラッシュ書込待ち
static volatile bool   s_cleared_notice   = false;  // SD 裏コマンドで解除された通知（1 回限り）
static bool            s_latch_task_queued = false; // Core0 がフラッシュ書込タスクを enqueue 済みか
static uint32_t        s_od_cond_since    = 0;      // 3.0V 未満条件が連続し始めた時刻
static uint32_t        s_od_usb_since     = 0;      // ラッチ中に USB 給電が連続し始めた時刻
static bool            s_od_usb_lock_due  = false;  // 通常画面から完全ロック画面へ入る要求
static bool            s_od_screen_active = false;  // いま全画面の過放電警告／ロックを出しているか
static uint32_t        s_od_last_usb_alert = 0;     // 完全ロック中に最後に警報を鳴らした時刻
static bool            s_od_batt_announced = false; // 電池単体の警告画面で 1 回目を鳴らしたか

static void charge_log_tick(uint32_t now);
static void charge_full_tick(uint32_t now);

// ADC の生の平均を電圧にする。ピーク追跡（get_input_voltage）は高い値を
// 数秒保持するので、ここでは使わない。
static float read_volt(uint8_t pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 4; i++) sum += analogRead(pin);
  return BATTERY_MULTIPLYER(sum / 4.0f);
}

static void sample() {
  s_volt   = read_volt(USB_VBUS_ADC_PIN);
  s_batt_v = read_volt(BATTERY_PIN);
}

// 異常の条件（1 回の測定ぶん）。
static bool fault_condition() {
  // ★ SW OFF のあいだは判定しない。電池は Q3/Q4 で両方向とも切り離されていて、
  //   壊れた充電 IC が電池で VBUS を持ち上げることが
  //   できない。このとき VBUS が 2.0〜4.3V なのは**弱い USB**（細いケーブル・へたった
  //   モバイルバッテリー）で、異常と言うと誤報になる。
  if (power_sw_off_on_usb()) return false;
  return s_volt >= POWER_FAULT_VBUS_MIN_V && s_volt < USB_VBUS_PRESENT_V;
}

bool power_fault_active() { return s_fault; }

bool usb_power_present() {
  if (s_fault) return false;
  return s_volt >= USB_VBUS_PRESENT_V;
}

bool power_sw_off_on_usb() {
  // ★ **USB の判定（usb_power_present()）を条件に入れないこと。** 本体が動いているのに
  //   電池が 0V に見えるなら、それだけで SW OFF と言い切れる（SW ON なら GPIO40 は電池の
  //   電圧で、保護回路付きの 1s は 2.5V を切らない。SW OFF なら電源は USB しかない）。
  //   USB を条件に入れると、細いケーブルで VBUS が一瞬 4.3V を割っただけで外れ、
  //   その瞬間に 0V が本物の電池電圧として電池低下の警告・無線・CSV へ流れる。
  // ★ 確定（s_swoff）を待たずに今の測定で答える。確定までの 2 秒間も 0V を本物として
  //   扱わないようにするため。
  return s_batt_v < CHARGE_SW_OFF_BATT_V;
}

bool power_charge_replug_needed() { return s_replug; }

// 地図が自機の状態を映しているか。ミラー中は機体、リプレイ中は過去のログ、デモ中は
// 仮想機体を映しているので、自機の充電の話は重ねない。
// （replay_voltage_active() はリプレイ中しか true にならないので getReplayMode() で足りる）
static bool showing_own_state() {
  return !getReplayMode() && !link_mirror_active() && !is_demo_active();
}

// 移動中か。**自機の** GNSS（ミラーを通さない）の対地速度で見る。
// ★ fix が無いときは静止とみなす（屋内で充電している場面が本命なので、fix 待ちで黙らせない）。
// ★ GNSS が抜けると stored_* が凍ったまま fix が残るので、接続も見る。
// ★ sAcc が悪い屋内測位（sAcc 2m/s 前後で偽の GS 2〜5m/s が出る）は移動とみなさない。
//   また 1 発のスパイクで 30 秒間ポップアップが消えないよう、立ち上がりにも継続時間（CHARGE_SW_MOVING_HOLD_MS）を置く。
// ★ 止まってもすぐには「静止」に戻さない（CHARGE_SW_STILL_MS）。信号待ちのたびに出たり消えたりしない。
static void update_moving(uint32_t now) {
  double lat, lon, gs, trk;
  const bool fix = get_gnss_connection() && gnss_get_own_fix(lat, lon, gs, trk);
  const float sacc_mps = get_gnss_sacc_mmps() * 0.001f;
  const float thresh = (CHARGE_SW_MOVING_SACC_K * sacc_mps > CHARGE_SW_MOVING_MPS)
                         ? (CHARGE_SW_MOVING_SACC_K * sacc_mps)
                         : CHARGE_SW_MOVING_MPS;
  const bool moving_now = fix && (sacc_mps <= CHARGE_SW_MOVING_SACC_MAX) && (gs > thresh);

  if (moving_now) {
    s_still_since = 0;
    if (!s_moving) {
      if (s_moving_since == 0) s_moving_since = now ? now : 1;
      else if (now - s_moving_since >= CHARGE_SW_MOVING_HOLD_MS) s_moving = true;
    }
  } else {
    s_moving_since = 0;
    if (s_moving) {
      if (s_still_since == 0) s_still_since = now ? now : 1;
      else if (now - s_still_since >= CHARGE_SW_STILL_MS) s_moving = false;
    }
  }
}

static uint16_t latch_calc_crc(const BattLatchRecord& r) {
  return link_crc16(reinterpret_cast<const uint8_t*>(&r), offsetof(BattLatchRecord, crc16));
}

static bool latch_rec_valid(const BattLatchRecord& r) {
  if (r.magic != BATT_LATCH_EE_MAGIC) return false;
  if (r.version != BATT_LATCH_EE_VERSION) return false;
  return r.crc16 == latch_calc_crc(r);
}

void power_latch_init_core1() {
  EEPROM.begin(BATT_LATCH_EE_TOTAL_SIZE);
  BattLatchRecord raw = {};
  EEPROM.get(BATT_LATCH_EE_ADDR, raw);
  if (!latch_rec_valid(raw)) {
    // 初回起動（0xFF）またはデータ破損時は未ラッチの初期構造体を RAM に用意する。
    // 毎起動の不要なフラッシュ消去を避けるため、ここでは commit しない。
    memset(&raw, 0, sizeof(raw));
    raw.magic   = BATT_LATCH_EE_MAGIC;
    raw.version = BATT_LATCH_EE_VERSION;
    raw.crc16   = latch_calc_crc(raw);
  }
  mutex_enter_blocking(&taskQueueMutex);
  s_latch_rec    = raw;
  s_boot_latched = (raw.latched != 0);
  s_latch_ready  = true;
  mutex_exit(&taskQueueMutex);
}

void power_latch_commit_core1() {
  BattLatchRecord local;
  bool do_commit = false;
  mutex_enter_blocking(&taskQueueMutex);
  if (s_commit_pending) {
    local = s_latch_rec;
    s_commit_pending = false;
    do_commit = true;
  }
  mutex_exit(&taskQueueMutex);
  if (!do_commit) return;

  // ★ taskQueueMutex を解放してから commit する（idleOtherCore とのデッドロック防止）。
  EEPROM.put(BATT_LATCH_EE_ADDR, local);
  const bool ok = EEPROM.commit();

  log_sdf("BATT LATCH committed to flash (ok=%d events=%u v=%.2fV)",
          ok ? 1 : 0, (unsigned)local.event_count, local.min_volt_mv / 1000.0f);
}

bool power_latch_unlock_core1(uint16_t* out_events, uint16_t* out_resets, uint16_t* out_min_mv) {
  BattLatchRecord local;
  bool was_latched = false;

  mutex_enter_blocking(&taskQueueMutex);
  was_latched = (s_latch_rec.latched != 0) || s_boot_latched || s_runtime_latched;
  s_latch_rec.magic   = BATT_LATCH_EE_MAGIC;
  s_latch_rec.version = BATT_LATCH_EE_VERSION;
  if (was_latched) {
    s_latch_rec.latched = 0;
    if (s_latch_rec.reset_count < 0xFFFF) s_latch_rec.reset_count++;
    s_latch_rec.crc16 = latch_calc_crc(s_latch_rec);
    s_cleared_notice  = true;
  }
  s_boot_latched    = false;
  s_runtime_latched = false;
  s_commit_pending  = false;
  local = s_latch_rec;
  mutex_exit(&taskQueueMutex);

  if (out_events) *out_events = local.event_count;
  if (out_resets) *out_resets = local.reset_count;
  if (out_min_mv) *out_min_mv = local.min_volt_mv;

  if (was_latched) {
    EEPROM.put(BATT_LATCH_EE_ADDR, local);
    EEPROM.commit();
  }
  return was_latched;
}

bool power_latch_ready() { return s_latch_ready; }

bool power_overdischarge_latched() {
  return s_boot_latched || s_runtime_latched;
}

bool power_overdischarge_boot_latched() {
  return s_boot_latched;
}

bool power_overdischarge_usb_active() {
  // 1) 通常の USB 給電（VBUS >= 4.3V）。
  //    ★ usb_power_present() は s_fault 確定後 false に張り付くため、ここでは s_volt を直接見る。
  //      接触不良や遅い挿抜で一度 s_fault が立ったあとに 5V USB が供給されているケースでも、
  //      過放電電池への充電は現に進行するためロックを解除してはいけない。
  if (s_volt >= USB_VBUS_PRESENT_V) return true;
  // 2) v7.1 で SW OFF のまま USB 給電中（GPIO40 < 0.5V）。
  //    いまは電池へ流れていないが、SW を入れた瞬間に充電が始まるので、SW OFF のうちからロックする。
  //    （2026-11-02 の回路変更の前の基板は、SW OFF でも Q3 のボディダイオード経由で電池へ流れた）
  if (power_sw_off_on_usb()) return true;
  // 3) 細いケーブルや弱い USB 電源で過放電電池を引いて VBUS が 4.3V 未満へ垂れている場合。
  //    MCP73831 は降圧リニア充電 IC（昇圧回路なし）なので、充電 IC 故障による電池からの逆流では
  //    VBUS（s_volt）が電池電圧（s_batt_v）を超えることは物理的にあり得ない。
  //    s_volt >= 2.0V かつ電池より 0.35V 超高いなら外部 USB から充電方向の電位がかかっている。
  if (s_volt >= POWER_FAULT_VBUS_MIN_V && s_volt > s_batt_v + 0.35f) return true;
  return false;
}

bool power_overdischarge_usb_lock_due() {
  return power_overdischarge_latched() && s_od_usb_lock_due;
}

void power_overdischarge_screen_enter() {
  sample();
  s_od_screen_active  = true;
  s_od_usb_lock_due   = false;
  s_od_usb_since      = 0;
  s_od_last_usb_alert = 0;
  s_od_batt_announced = false;
}

void power_overdischarge_screen_exit() {
  s_od_screen_active = false;
  s_od_usb_lock_due  = false;
  s_od_usb_since     = 0;
}

bool power_take_overdischarge_cleared() {
  bool v = false;
  mutex_enter_blocking(&taskQueueMutex);
  if (s_cleared_notice) {
    v = true;
    s_cleared_notice = false;
  }
  mutex_exit(&taskQueueMutex);
  return v;
}

// ---- 過放電のあとの一番低い電圧（settings.h の BATT_MIN_FILE。2026-12-01〜）----
// SD から読んだ値（Core1 が書く）と、この起動で見た値（Core0）。どちらも「どのラッチの話か」（event_count）を持つ。
static volatile bool     s_bmin_sd_ok     = false;
static volatile uint16_t s_bmin_sd_events = 0;
static volatile uint16_t s_bmin_sd_mv     = 0;
static uint16_t s_bmin_events  = 0;        // s_bmin_mv がどのラッチの分か（0 = まだ見ていない）
static uint16_t s_bmin_mv      = 0;        // この起動で見た一番低い候補 [mV]（0 = まだ）
static uint16_t s_bmin_saved   = 0;        // SD へ書いた（または SD にあった）値 [mV]（0 = まだ）
static uint16_t s_bmin_win_mv  = 0;        // いまの窓の最大 [mV]
static uint32_t s_bmin_win_t0  = 0;        // いまの窓の始まり（0 = 窓なし）

void power_batt_min_set_loaded_core1(bool ok, uint16_t events, uint16_t min_mv) {
  // ★ 先に ok を落としてから書き換える（Core0 が途中で読んでも、新しい回数と古い電圧の組を使わない）
  s_bmin_sd_ok = false;
  __dmb();
  s_bmin_sd_events = events;
  s_bmin_sd_mv     = min_mv;
  __dmb();
  s_bmin_sd_ok     = ok;
}

bool power_batt_min_mv(uint16_t* out_mv) {
  BattLatchRecord rec;
  power_get_overdischarge_record(&rec);
  if (rec.event_count == 0) return false;
  uint16_t mv = 0;
  if (s_bmin_sd_ok && s_bmin_sd_events == rec.event_count && s_bmin_sd_mv > 0) mv = s_bmin_sd_mv;
  if (s_bmin_events == rec.event_count && s_bmin_mv > 0 && (mv == 0 || s_bmin_mv < mv)) mv = s_bmin_mv;
  if (mv == 0) return false;
  if (out_mv) *out_mv = mv;
  return true;
}

// ラッチ中に電池だけで動いている間、BATT_MIN_WINDOW_MS ごとの窓の最大のうち一番低いものを覚え、
// BATT_MIN_SAVE_STEP_MV 下がるたびに SD へ書く（Core1。mysd.cpp の batt_min_save_sd）。
// ★ 窓の最大を使うのは、一瞬の負荷の落ち込みで「そこまで下がった」としないため（残るのは 5 秒ずっとその値以下だった値）。
// ★ SW OFF の過渡（1.8V 未満）・USB・電源の異常の間は窓を捨てる（電池を測れていない）。
static void batt_min_tick(uint32_t now) {
  if (!power_overdischarge_latched()) { s_bmin_win_t0 = 0; return; }
  BattLatchRecord rec;
  power_get_overdischarge_record(&rec);
  if (rec.event_count == 0) return;
  if (s_bmin_events != rec.event_count) {   // 新しいラッチ（または起動して初めて）
    s_bmin_events = rec.event_count;
    s_bmin_mv     = 0;
    s_bmin_saved  = 0;
    s_bmin_win_t0 = 0;
  }
  // SD にこのラッチの記録があれば、それより下がったときだけ書く
  if (s_bmin_sd_ok && s_bmin_sd_events == rec.event_count && s_bmin_sd_mv > 0 &&
      (s_bmin_saved == 0 || s_bmin_sd_mv < s_bmin_saved))
    s_bmin_saved = s_bmin_sd_mv;

  const bool measurable = !usb_power_present() && !power_sw_off_on_usb() && !power_fault_active() &&
                          s_batt_v >= BAT_OVERDISCHARGE_MIN_VALID_V;
  if (!measurable) { s_bmin_win_t0 = 0; return; }
  const uint16_t v_mv = (uint16_t)lroundf(s_batt_v * 1000.0f);
  if (s_bmin_win_t0 == 0) { s_bmin_win_t0 = now ? now : 1; s_bmin_win_mv = v_mv; return; }
  if (v_mv > s_bmin_win_mv) s_bmin_win_mv = v_mv;
  if (now - s_bmin_win_t0 < BATT_MIN_WINDOW_MS) return;

  // 窓が閉じた: この 5 秒はずっと s_bmin_win_mv 以下で、その最大が s_bmin_win_mv
  const uint16_t cand = s_bmin_win_mv;
  s_bmin_win_t0 = now ? now : 1;
  s_bmin_win_mv = v_mv;
  if (s_bmin_mv != 0 && cand >= s_bmin_mv) return;
  s_bmin_mv = cand;
  if (s_bmin_saved != 0 && cand + BATT_MIN_SAVE_STEP_MV > s_bmin_saved) return;
  if (enqueueTask(createSaveBattMinTask(rec.event_count, rec.min_volt_mv, cand))) {
    s_bmin_saved = cand;
    enqueueTask(createLogSdfTask("BATT MIN after overdischarge: %.2fV (events=%u)", cand / 1000.0f,
                                 (unsigned)rec.event_count));
  }
}

void power_get_overdischarge_record(BattLatchRecord* out) {
  if (!out) return;
  mutex_enter_blocking(&taskQueueMutex);
  *out = s_latch_rec;
  mutex_exit(&taskQueueMutex);
}

float power_get_vbus_voltage() { return s_volt; }

bool power_sw_off_notice_active() {
  // !s_fault / !s_hot / !power_overdischarge_latched():
  // 過放電ラッチ中・電源経路異常・高温充電中は「充電しないで」の状態なので、
  // 「SW を入れて充電して」の案内は絶対に出さない。
  return s_swoff && !s_fault && !s_hot && !power_overdischarge_latched() &&
         !s_moving && showing_own_state();
}

bool  power_charge_hot_active() { return s_hot; }
float power_charge_hot_temp()   { return s_hot_temp; }

void power_format_status(char* buf, size_t n) {
  const char* hot = s_hot ? " hot" : "";
  const char* od  = power_overdischarge_latched() ? " od" : "";
  char bk[40] = "";
  // aon= は v7.2 の「いま切っても主電池で BT1 を保てる時間」（rtc_backup.cpp）。v7.1 は出さない
  if (rtc_backup_known()) {
#if defined(PONS_MAINBOARD_REV) && PONS_MAINBOARD_REV >= 72
    snprintf(bk, sizeof(bk), " bk=%.1fh aon=%.0fh fast=%.0fh", rtc_backup_hours(), rtc_backup_aon_hours(),
             rtc_backup_fast_hours());
#else
    snprintf(bk, sizeof(bk), " bk=%.1fh fast=%.0fh", rtc_backup_hours(), rtc_backup_fast_hours());
#endif
  }
  snprintf(buf, n, "usb=%d vbus=%.2fV%s%s%s%s", usb_power_present() ? 1 : 0, s_volt,
           power_sw_off_on_usb() ? " sw=off" : "", hot, od, bk);
}

void power_setup() {
  sample();
  s_last_sample = millis();
}

static void enqueue_overdischarge_alert() {
  // 警告トーン（2637Hz 150ms × 4 回、solo_play=true）→ 音声の順で鳴らす。
  // solo_play=true にしておくことで、4 音が鳴り終わるまで音声が pending_wav で待ち、
  // トーンと音声が重ならずに順番に再生される（src/sound.cpp）。
  // ★ 最低音量 60: 過放電電池への充電は発火の恐れがあるため、音量 0 設定でも鳴らす
  //   （power_fault.wav / charge_hot.wav と同じ例外。docs/pons_sound.md §5）。
  enqueueTask(createPlayMultiToneTask(BATT_OVERDISCHARGE_TONE_FREQ,
                                      BATT_OVERDISCHARGE_TONE_DUR_MS,
                                      BATT_OVERDISCHARGE_TONE_COUNT,
                                      BATT_OVERDISCHARGE_TONE_PRIORITY, 60, true));
  enqueueTask(createPlayWavTask(BATT_OVERDISCHARGE_WAV_FILE, BATT_OVERDISCHARGE_TONE_PRIORITY, 60));
}

// 過放電（3.0V 未満）の監視・フラッシュ記録要求・警告画面中の警報送出。
static void overdischarge_tick(uint32_t now) {
  if (!s_latch_ready) return;

  // キュー満杯で TASK_LATCH_BATT_OVERDISCHARGE の enqueue に失敗していた場合のみ再送する。
  // ★ isTaskInQueue / isTaskRunning の別ロック確認は Core1 の完了タイミングと TOCTOU 競合して
  //   重複書き込みを起こし得るため、Core0 ローカルの s_latch_task_queued で一意に管理する。
  if (!power_overdischarge_latched()) {
    s_latch_task_queued = false;
  } else if (s_commit_pending && !s_latch_task_queued) {
    s_latch_task_queued = enqueueTask(createLatchBattTask());
  }

  // 1) 未ラッチ時の 3.0V 未満連続監視（既にラッチ済みなら再 commit は絶対に行わない）
  if (!power_overdischarge_latched()) {
    const float peak_v = get_input_voltage();
    const bool measurable = !usb_power_present() && !power_sw_off_on_usb() && !power_fault_active();
    // 生 ADC（s_batt_v）とピーク追跡（peak_v）の両方が [1.80V, 3.00V) にあることを要求する:
    //   - 一瞬の重負荷ドロップは peak_v が >=3.00V に残るので除外される
    //   - SW OFF スライド時は s_batt_v が即座に <1.80V（0V）へ落ちるので除外される
    const bool under_3v = measurable &&
                          now >= BAT_OVERDISCHARGE_ARM_MS &&
                          s_batt_v >= BAT_OVERDISCHARGE_MIN_VALID_V &&
                          s_batt_v <  BAT_OVERDISCHARGE_VOLTAGE &&
                          peak_v   >= BAT_OVERDISCHARGE_MIN_VALID_V &&
                          peak_v   <  BAT_OVERDISCHARGE_VOLTAGE;
    if (!under_3v) {
      s_od_cond_since = 0;
    } else if (s_od_cond_since == 0) {
      s_od_cond_since = now ? now : 1;
    } else if (now - s_od_cond_since >= BAT_OVERDISCHARGE_HOLD_MS) {
      s_od_cond_since = 0;

      uint8_t  flags = 0;
      uint32_t jst_date = 0;
      uint32_t jst_time = 0;
      if (!getReplayMode() && s_moving) flags |= BATT_LATCH_FLAG_MOVING;
      if (!getReplayMode()) {
        const GnssDate gd = get_gnss_date();
        const GnssTime gt = get_gnss_time();
        if (gd.isValid() && gt.isValid() && gd.year() >= 2020) {
          int y = gd.year(), mo = gd.month(), d = gd.day(), h = gt.hour();
          utcToJst(&y, &mo, &d, &h);
          jst_date = (uint32_t)y * 10000U + (uint32_t)mo * 100U + (uint32_t)d;
          jst_time = (uint32_t)h * 10000U + (uint32_t)gt.minute() * 100U + (uint32_t)gt.second();
          flags |= BATT_LATCH_FLAG_JST_VALID;
        }
      }
      const uint16_t mv = (uint16_t)lroundf(s_batt_v * 1000.0f);
      const uint32_t up = now / 1000UL;
      uint16_t ev_cnt = 0;

      mutex_enter_blocking(&taskQueueMutex);
      s_latch_rec.magic         = BATT_LATCH_EE_MAGIC;
      s_latch_rec.version       = BATT_LATCH_EE_VERSION;
      s_latch_rec.latched       = 1;
      s_latch_rec.flags         = flags;
      s_latch_rec.min_volt_mv   = mv;
      if (s_latch_rec.event_count < 0xFFFF) s_latch_rec.event_count++;
      ev_cnt                    = s_latch_rec.event_count;
      s_latch_rec.date_yyyymmdd = jst_date;
      s_latch_rec.time_hhmmss   = jst_time;
      s_latch_rec.uptime_sec    = up;
      s_latch_rec.crc16         = latch_calc_crc(s_latch_rec);
      s_runtime_latched         = true;
      s_commit_pending          = true;
      mutex_exit(&taskQueueMutex);

      // ★ フライト中（電池単体）はフラッシュ記録とテキストログのみ。新警告も音声も出さない。
      s_latch_task_queued = enqueueTask(createLatchBattTask());
      enqueueTask(createLogSdfTask(
        "BATT OVERDISCHARGE LATCHED: raw=%.2fV peak=%.2fV events=%u moving=%d date=%lu time=%06lu",
        s_batt_v, peak_v, (unsigned)ev_cnt, (flags & BATT_LATCH_FLAG_MOVING) ? 1 : 0,
        (unsigned long)jst_date, (unsigned long)jst_time));
    }
  }

  // 1') ラッチ中に電池だけで動いている間の一番低い電圧（解除の判断の材料。上の batt_min_tick）
  batt_min_tick(now);

  // 2) 全画面の警告／完全ロック表示中の警報送出
  if (s_od_screen_active) {
    if (power_overdischarge_usb_active()) {
      // USB 接続中（完全ロック）: 初回は即座に、以降は BATT_LATCH_ALERT_MS（30秒）ごとに繰り返す。
      // ケーブル接触不良で USB 判定が一瞬切れても s_od_last_usb_alert はリセットしない（連打防止）。
      if (s_od_last_usb_alert == 0 || now - s_od_last_usb_alert >= BATT_LATCH_ALERT_MS) {
        s_od_last_usb_alert = now ? now : 1;
        s_od_batt_announced = true;
        enqueue_overdischarge_alert();
      }
    } else if (!s_od_batt_announced) {
      // 電池単体での起動警告画面: 警告トーン＋音声を 1 回だけ鳴らす
      s_od_batt_announced = true;
      enqueue_overdischarge_alert();
    }
    return;
  }

  // 3) 通常画面で動作中にラッチ済みの状態で USB が挿されたら、完全ロック画面へ遷移させる
  //    （電池単体で起動警告を抜けた後に USB を挿した場合・同一セッションで 3.0V 割れ後に挿した場合の両方）
  if (power_overdischarge_latched() && power_overdischarge_usb_active()) {
    if (s_od_usb_since == 0) {
      s_od_usb_since = now ? now : 1;
    } else if (now - s_od_usb_since >= BATT_LATCH_USB_HOLD_MS) {
      s_od_usb_lock_due = true;
    }
  } else {
    s_od_usb_since    = 0;
    s_od_usb_lock_due = false;
  }
}

// SW を OFF にしたまま USB で充電している、の確定と読み上げ。
// ★ 読み上げは**この回に 1 度だけ**。一晩充電する場面で繰り返すとうるさい。画面には出し続ける。
// ★ 読み上げたあとに SW が入ったら charge_sw_on.wav で知らせる。同じ排他グループなので、
//   割り込まれて pending に残っていた「切れています」もここで捨てられる
//   （残すと SW を入れたあとに「切れています」と嘘を喋る。docs/pons_sound.md §3）。
// ★ USB のまま SW が入ったら、USB を抜くまで「挿し直して」を出す（s_replug。2026-11-25〜）。
//   SW OFF のあいだ充電 IC（MCP73831）は電池が見えず「充電 → すぐ終了」をくり返していて（docs/pons_power.md §4.1）、
//   SW が入った瞬間はたいてい「終了」にいる。終了から充電をやり直すのは電池が再充電の電圧（4.20V の 94〜96.5%、
//   約 3.95〜4.05V。データシート 4.8 Automatic Recharge）を下回ったときだけなので、それより高い電池は充電されない。
//   USB を挿し直せば充電 IC は必ず充電をやり直す。2026-11-20 の log.txt で、ほぼ満充電の電池（4.18V）が 20 分充電されず、
//   電圧が上がらないのを「上昇停止」と見て FULL になった（抜くと 94%）。
//   電池の電圧では見分けない（充電が始まっていても頼む。挿し直しても害は無い）。FULL のあとは頼まない（もう満充電）。
//   一瞬だけ切れても充電 IC は終了に入るので、確定（s_swoff）を待たず OFF を 1 回でも見たら（s_swoff_since）対象にする。
static void sw_off_tick(uint32_t now) {
  if (!getReplayMode()) update_moving(now);   // リプレイ中の速度は過去のログなので見ない
  if (!usb_power_present()) s_replug = false;   // 抜いた。挿せば充電 IC は充電をやり直す

  if (!power_sw_off_on_usb()) {
    if (s_swoff_since != 0 && usb_power_present() && power_charging_percent() < 100) {
      if (!s_replug) enqueueTask(createLogSdfTask("CHG REPLUG: SW ON on USB (batt=%.2fV). Charger may not restart until USB is replugged", s_batt_v));
      s_replug = true;
    }
    s_swoff_since = 0;
    if (s_swoff) {
      // ここへ来るのは電池電圧が読めるようになったとき＝SW が入ったときだけ
      // （SW OFF のまま USB を抜けば本体ごと止まる）。
      s_swoff = false;
      enqueueTask(createLogSdfTask("CHARGE: SW ON (batt=%.2fV)", s_batt_v));
      // 「電源スイッチが入りました。USB を挿し直してください。」なので、挿し直しを頼まない FULL のときは鳴らさない
      if (s_swoff_said && s_replug && !power_overdischarge_latched())
        enqueueTask(createPlayWavTask("wav/charge_sw_on.wav", 1, 0, WAV_EXCL_CHARGE_SW));
    }
    s_swoff_said = false;
    return;
  }
  if (!s_swoff) {
    if (s_swoff_since == 0) { s_swoff_since = now ? now : 1; return; }   // 0 は「まだ」の印
    if (now - s_swoff_since < CHARGE_SW_OFF_HOLD_MS) return;
    s_swoff = true;
    enqueueTask(createLogSdTask("CHARGE: SW OFF on USB (battery cut off by Q3, will not charge fully)"));
  }
  // 優先度は最低（1）、最低音量なし。画面に出ているので、音量 0 の機体まで鳴らす話ではない。
  if (!s_swoff_said && now >= CHARGE_SW_OFF_ARM_MS && power_sw_off_notice_active()) {
    s_swoff_said = true;
    enqueueTask(createPlayWavTask("wav/charge_sw_off.wav", 1, 0, WAV_EXCL_CHARGE_SW));
  }
}

// 高温での充電（上の ■）。USB がつながっている間だけ見る。
// ★ 温度は get_airdata_temperature()（MS5611 の実測。リプレイでも差し替わらない）。
// ★ 電源経路の異常のあいだは見ない（usb_power_present() が false になる）。あちらが優先。
// ★ ミラー中・リプレイ中・デモ中も出す。**自機が熱い**という話なので、電源経路の異常と同じく
//   「ミラー中に自機の状態を混ぜない」の例外（docs/pons_power.md）。
static void charge_hot_tick(uint32_t now) {
  const bool watch = usb_power_present() && get_airdata_ok();
  const float t = watch ? get_airdata_temperature() : 0.0f;
  if (!watch) {
    if (s_hot) {
      const char* why = usb_power_present() ? "temperature sensor lost"
                      : (s_fault ? "power fault" : "USB removed");
      enqueueTask(createLogSdfTask("CHARGE HOT cleared (%s)", why));
    }
    s_hot = false;
    s_hot_since = 0;
    return;
  }
  s_hot_temp = t;
  if (!s_hot) {
    if (t < CHARGE_HOT_C) { s_hot_since = 0; return; }
    if (s_hot_since == 0) { s_hot_since = now ? now : 1; return; }       // 0 は「まだ」の印
    if (now - s_hot_since < CHARGE_HOT_HOLD_MS) return;
    s_hot = true;
    s_hot_alert = 0;
    enqueueTask(createLogSdfTask("CHARGE HOT: %.1fC (limit %.0fC while charging)", t, CHARGE_HOT_C));
  } else if (t <= CHARGE_HOT_CLEAR_C) {
    s_hot = false;
    s_hot_since = 0;
    enqueueTask(createLogSdfTask("CHARGE HOT cleared: %.1fC", t));
    return;
  }
  // 過放電ロック画面中は優先度 4 で「USB を外して」と鳴らしているので重ねない
  if (!s_od_screen_active &&
      (s_hot_alert == 0 || now - s_hot_alert >= CHARGE_HOT_ALERT_MS)) {
    s_hot_alert = now;
    // 「充電中の温度が高すぎます。USBを外して、涼しい場所で冷ましてください。」
    // ★ 最低音量 60: 電池の仕様外の充電で、発火の恐れにつながるので電源経路の異常と同じ扱い
    //   （docs/pons_sound.md §5）。
    enqueueTask(createPlayWavTask("wav/charge_hot.wav", 3, 60));
  }
}

void power_tick() {
  const uint32_t now = millis();
  if (now - s_last_sample < POWER_SAMPLE_MS) return;
  s_last_sample = now;
  sample();

  // USB 物理通電時間の追跡（SW OFF/ON でも USB が給電されている限り保持する）
  if (usb_power_present()) {
    if (s_usb_connected_ms == 0) s_usb_connected_ms = now ? now : 1;
    s_usb_absent_since = 0;
  } else {
    s_usb_connected_ms = 0;
    // ミラー中に消した充電ポップアップは、USB を抜いたら（挿し直したら）また出す。★ 細いケーブルで VBUS が一瞬
    //   4.3V を割るだけで戻らないよう、抜けた状態が CHG_POPUP_REARM_USB_OFF_MS 続いてから戻す
    if (s_usb_absent_since == 0) s_usb_absent_since = now ? now : 1;
    else if (now - s_usb_absent_since >= CHG_POPUP_REARM_USB_OFF_MS) s_chg_popup_mirror_dismissed = false;
  }

  sw_off_tick(now);
  charge_full_tick(now);   // 満充電ラッチ（下のゲッターは読むだけ）。charge_log_tick より先に
  rtc_backup_tick();       // GNSS のバックアップ電池の推定（rtc_backup.cpp）
  charge_hot_tick(now);
  overdischarge_tick(now);
  charge_log_tick(now);

  if (!s_fault) {
    if (now < POWER_FAULT_ARM_MS || !fault_condition()) {
      s_cond_since = 0;
    } else if (s_cond_since == 0) {
      s_cond_since = now ? now : 1;   // 0 は「まだ」の印
    } else if (now - s_cond_since >= POWER_FAULT_HOLD_MS) {
      s_fault = true;
      s_last_alert = 0;
      enqueueTask(createLogSdfTask("POWER FAULT: VBUS=%.2fV (not USB, not 0)", s_volt));
    }
  }

  // 過放電の USB 完全ロック画面中は同じ優先度 4 で 30 秒おきに「USB を外して」と鳴らしているため、
  // 同優先度の power_fault.wav が文の途中で割り込んで互いを潰し合わないよう抑止する
  // （電池単体の警告画面中は 1 回しか鳴らさないため、充電 IC 故障があれば power_fault.wav を鳴らす）。
  if (s_fault && !(s_od_screen_active && power_overdischarge_usb_active()) &&
      (s_last_alert == 0 || now - s_last_alert >= POWER_FAULT_ALERT_MS)) {
    s_last_alert = now;
    // 「電源回路に異常があります。すぐにスイッチを切って、電池とUSBを外してください。」
    // ★ 文言は v7 と v7.1 の両方で正しい手順にしてある（v7 は電池を抜くしかなく、v7.1 は
    //   SW で切れる。画面の POWER_FAULT_ACTION_TEXT は基板ごとに違うが、音声はその和）。
    // ★ 最低音量 60 は電池警告だけの約束だが、これは**発火の恐れ**なので例外にする
    //   （音量 0 の機体でも聞こえないと意味が無い）。docs/pons_sound.md §5。
    enqueueTask(createPlayWavTask("wav/power_fault.wav", 4, 60));
  }
}

// ============================================================
//  USB 充電中の残量(%)・残り時間推定（docs/pons_charge_estimation.md）
// ============================================================
// 完全ステートレス物理モデル ＋ 満充電ラッチ（定数は settings.h の CHG_*）:
// 1) ロードシェアリング（Q2+D3）により、USB 給電中は本体負荷電流が電池経路に流れない。
// 2) ADC 測定点 BATPWR は F1 と Q3/Q4/保護回路の中間点にある。
//    - CC モード (< CHG_CV_START_V = 4.088V): 下流の IR ドロップ（CHG_CC_DROP_V = 112mV）を引いてセル開放電圧を逆算。
//    - CV モード (>= 4.088V): 電流減衰により BATPWR は 4.088V〜4.200V へ上昇。
//      上流・下流が対称抵抗のため BATPWR = (4.20V + V_cell) / 2 となり、
//      V_cell = 2 * BATPWR - 4.20V で完全連続（4.088V で 3.976V、4.200V で 4.20V）に推計。
//    ★ 2026-11-11 までは回路からの見積もり（75mV・4.125V）だった。実機の CHG UNPLUG で測り直した（settings.h）。
// 2') 残量 % は、セル開放電圧から CHG_LOAD_DROP_V（電池だけで動くときの本体の電流ぶん、30mV）を引いてから
//    battery_percent() にかける。電池のときの % は BATPWR（負荷のかかった電圧）をそのまま換算しているので、
//    こうしないと USB を抜いた瞬間に % が下がる（2026-11-11 まで 8〜10% 下がっていた。TODO の「USB を抜くと約 7% 下がる」）。
//    満充電ラッチで 100% を出したあとに抜くと 92〜94% に落ちていたので、2026-11-13 に目盛りの上端（BAT_FULL_VOLTAGE）を
//    4.2 → 4.15V にした（抜いた直後に電池で読める値）。そのぶん CV の終わりのほうでは推定のセル電圧が上端を越えるので、
//    満充電ラッチの前は 99% で止める（100% と緑は FULL だけ）。
//    残り時間は % ではなく下の charge_progress_pct()（CHG_REG_V を上端にした、それまでの目盛り）で出す。
//    CHG_CC_MIN_PER_PCT・CHG_CV_MIN はその目盛りで実機に合わせてあるため。
// 3) 満充電ラッチ（課題5対策）:
//    MCP73831 の充電終止後に充電電流がゼロになるとセル電圧は 4.15〜4.19V へ自然緩和し、
//    CV 式を当て続けると 90% 前後に落ちて見えるため、一度満充電と確定したら USB を抜くまで
//    FULL（100%、残り0分）をラッチ保持する（CHG_RECHARGE_V = 4.05V 割れで解除）。
//    ★ 2026-11-13 まではピーク追跡値（get_input_voltage()）>= 4.190V で即ラッチしていたが、
//      実機では V_REG 公差（4.168〜4.232V）等で 4.21V まで上がる個体があり、4.19V 到達時点で
//      まだ充電中（抜くと 91〜92%、赤 LED 点灯中）なのに 40〜50 分早く FULL になっていた。
//      そのため生平均 s_batt_v の平滑値を用い、CV 終盤（CHG_FULL_MIN_V 以上）で上昇停止（飽和）
//      またはピークからの終止折り返し（自然緩和）を検出してからラッチする。
//    ※ 充電完了後に USB を挿したまま本体を再起動した場合は RAM のラッチが消えるため、
//       緩和したセル電圧に基づき「CHG 90〜96%」前後が表示される限界はある。
static bool     s_chg_full_latched       = false;
static uint32_t s_chg_start_ms           = 0;  // USB 充電開始時刻 [ms]
static uint32_t s_chg_full_since_ms      = 0;  // 満充電ラッチ到達時刻 [ms]
static uint32_t s_chg_tail_since_ms      = 0;  // この充電で平滑 BATPWR が CHG_REG_V に着いた時刻 [ms]（0 = まだ）。残り時間の終わりの部分（CHG_TAIL_MIN）の起点
static uint32_t s_chg_popup_snooze_since = 0;  // 充電ポップアップをスヌーズした時刻 [ms]

// 満充電ラッチを決める（power_tick() から 250ms ごと）。
// ★ 2026-11-08 まではこの判定を power_estimated_cell_voltage() の中でしていて、**描画から呼ばれたときに
//   ラッチが立ったり落ちたりしていた**（CLAUDE.md「描画に判断を混ぜない」）。下のゲッターは読むだけ。
// ★ USB を抜いたら消す。SW OFF の間は電池が切り離されていて電圧が読めないので、ラッチ自体は保つ。
static void charge_full_tick(uint32_t now) {
  static bool     s_was_charging      = false;
  static uint32_t s_last_tick_ms      = 0;
  static uint32_t s_chg_enter_ms      = 0;     // 平滑フィルタの立ち上げ開始時刻 [ms]
  static float    s_chg_lp            = 0.0f;  // s_batt_v の平滑値（ピーク追跡は使わない）
  static float    s_chg_peak_v        = 0.0f;  // ウォームアップ後の最高平滑電圧 [V]
  static float    s_chg_ref_v         = 0.0f;  // 飽和タイマー基準電圧 [V]
  static uint32_t s_chg_ref_ms        = 0;     // 最後に CHG_FULL_PEAK_STEP_V 以上上がった時刻
  static uint32_t s_chg_drop_since_ms = 0;     // ピークから CHG_FULL_DROP_V 以上下がり始めた時刻
  static uint32_t s_full_tone_ms      = 0;     // 最後に満充電の音を鳴らした時刻（0 = この USB 接続でまだ鳴らしていない）

  auto reset_watch = [&]() {
    s_chg_peak_v        = 0.0f;
    s_chg_ref_v         = 0.0f;
    s_chg_ref_ms        = 0;
    s_chg_drop_since_ms = 0;
  };

  // ★ 満充電の間は明るく上がっていく音（ド・ミ・ソ・ド。最後を伸ばす）を鳴らす（2026-11-23〜、ユーザー）。
  //   ・満充電になったらすぐ鳴らし、そのあと CHG_FULL_TONE_INTERVAL_MS（5 分）ごとに USB を抜くまで鳴らし続ける。
  //     2026-11-25 までは USB を挿している間に 1 回だけで、聞き逃すと満充電に気づけなかった（ユーザー）
  //   ・満充電のあと下がって充電し直している間（画面は CHG 9x%）は鳴らさない。また満充電になったら続きを鳴らす
  //   ・SW OFF のまま USB の間も鳴らさない（下の早い return。充電は止まっていて、画面は SW OFF）
  //   ・動いているとき（自機の GNSS。update_moving()）は鳴らさない。飛行中に USB で給電して満充電になっても、
  //     パイロットの気を散らさないため（画面の FULL はそのまま出る）。止まったら、間隔が空いていればすぐ鳴らす
  //   ・受信の上がる 3 音（ラ・ド#・ミ ×2）・ボタンの 2 音（1568→2093Hz）と聞き分けられるよう、4 音で最後を長くした
  auto full_tone_tick = [&]() {
    if (s_moving) return;
    if (s_full_tone_ms != 0 && now - s_full_tone_ms < CHG_FULL_TONE_INTERVAL_MS) return;
    s_full_tone_ms = now ? now : 1;
    enqueueTask(createPlayMultiToneTask(1047, 120, 1, 2));   // ド
    enqueueTask(createPlayMultiToneTask(1319, 120, 1, 2));   // ミ
    enqueueTask(createPlayMultiToneTask(1568, 120, 1, 2));   // ソ
    enqueueTask(createPlayMultiToneTask(2093, 450, 1, 2));   // ド（1 オクターブ上を伸ばす）
  };

  const uint32_t dt = (s_last_tick_ms == 0) ? POWER_SAMPLE_MS : (now - s_last_tick_ms);
  s_last_tick_ms = now;

  if (!usb_power_present()) {
    s_chg_full_latched  = false;
    s_chg_full_since_ms = 0;
    s_chg_tail_since_ms = 0;
    s_full_tone_ms      = 0;
    s_was_charging      = false;
    s_chg_enter_ms      = 0;
    s_chg_lp            = 0.0f;
    reset_watch();
    return;
  }
  if (power_sw_off_on_usb()) {
    // SW OFF 中は s_batt_v が 0V になるため、ラッチは保持しつつ SW ON 復帰時にフィルタをやり直す
    s_was_charging = false;
    return;
  }

  if (!s_was_charging) {
    s_was_charging      = true;
    s_chg_enter_ms      = now ? now : 1;
    s_chg_lp            = s_batt_v;
    s_chg_tail_since_ms = 0;   // 挿した・SW を入れ直した充電は終わりの部分を数え直す（長めに出る側）
    reset_watch();
  } else {
    float k = (float)dt / (float)CHG_FULL_LP_TAU_MS;
    if (k > 1.0f) k = 1.0f;
    s_chg_lp += (s_batt_v - s_chg_lp) * k;
  }

  // ★ USB の挿し直し待ち（s_replug）のあいだは満充電を決めない。充電 IC が充電していないと電圧が上がらず、
  //   上の「上昇停止 20 分」で FULL になる（2026-11-20 の log.txt。sw_off_tick() の説明）。
  if (s_replug) return;

  if (s_chg_full_latched) {
    if (s_chg_lp < CHG_RECHARGE_V) {
      s_chg_full_latched  = false;
      s_chg_full_since_ms = 0;
      s_chg_tail_since_ms = 0;   // 充電し直し。終わりの部分は電圧が上端に戻ってから数え直す
      reset_watch();
      return;
    }
    full_tone_tick();   // 満充電の間は 5 分ごと
    return;
  }

  // 接続／SW ON 直後の単発ノイズが偽ピークにならないよう、平滑フィルタが落ち着くまで待つ
  if (now - s_chg_enter_ms < CHG_FULL_WARMUP_MS) return;

  // 電圧の上端（平滑 BATPWR が CHG_REG_V）に着いた時刻。残り時間はここから CHG_TAIL_MIN を数え下げる
  // （power_charging_remaining_min()）。★ 一度着いたら、この充電の間は上端の前後で揺れても数え直さない
  //   （ログの 1 分ごとの rem が 4m と 1m を行き来していた。数え直すと残り時間が跳ねる）。
  if (s_chg_tail_since_ms == 0 && s_chg_lp >= CHG_REG_V) s_chg_tail_since_ms = now ? now : 1;

  // ★ 一度 CHG_FULL_MIN_V に届いたら、下へ戻っても監視を消さない（2026-11-13、BUG-81）。以前は「ピークが
  //   CHG_FULL_DROP_MIN_V（4.180V）に届いていない」ときも消していて、V_REG が公差の下寄り（最小 4.168V）でピークが
  //   4.170〜4.180V にとどまる個体は、平滑値が 4.170V をまたいで揺れるたびに 20 分の飽和の計時が 0 に戻り、
  //   終止して緩和したあとも下の 2) が使えず、USB をつないでいる間ずっと FULL にならなかった。
  if (s_chg_lp < CHG_FULL_MIN_V && s_chg_peak_v < CHG_FULL_MIN_V) {
    reset_watch();
    return;
  }

  if (s_chg_lp > s_chg_peak_v) s_chg_peak_v = s_chg_lp;

  if (s_chg_lp >= CHG_FULL_MIN_V &&
      (s_chg_ref_ms == 0 || s_chg_lp >= s_chg_ref_v + CHG_FULL_PEAK_STEP_V)) {
    s_chg_ref_v  = s_chg_lp;
    s_chg_ref_ms = now ? now : 1;
  }

  // 1) 飽和（上昇停止）: CHG_FULL_MIN_V に届いてから一定時間 CHG_FULL_PEAK_STEP_V 以上の増加がない。
  //    ★ 判定のときに平滑値が CHG_FULL_MIN_V 以上であることは求めない（BUG-81）。終止して下がっているのも「上がっていない」で、
  //      V_REG の低い個体は 2) を使えない（ピークが CHG_FULL_DROP_MIN_V に届かない）ので、こちらで拾う。
  const bool plateau_full = (s_chg_peak_v >= CHG_FULL_MIN_V) &&
                            (s_chg_ref_ms != 0) &&
                            (now - s_chg_ref_ms >= CHG_FULL_PLATEAU_MS);

  // 2) 終止後の折り返し（自然緩和）: ピークから CHG_FULL_DROP_V 以上下がった状態が続く
  bool drop_full = false;
  if (s_chg_peak_v >= CHG_FULL_DROP_MIN_V && s_chg_lp <= s_chg_peak_v - CHG_FULL_DROP_V) {
    if (s_chg_drop_since_ms == 0) s_chg_drop_since_ms = now ? now : 1;
    else if (now - s_chg_drop_since_ms >= CHG_FULL_DROP_HOLD_MS) drop_full = true;
  } else {
    s_chg_drop_since_ms = 0;
  }

  if (plateau_full || drop_full) {
    s_chg_full_latched = true;
    if (s_chg_full_since_ms == 0) s_chg_full_since_ms = now ? now : 1;
    full_tone_tick();   // 満充電になった（上の full_tone_tick の説明）
  }
}

float power_estimated_cell_voltage() {
  const float v = get_input_voltage();
  if (!usb_power_present()) return v;
  // SW OFF 中は電池経路が切り離されているため実測電圧（0V近辺）を返す
  if (power_sw_off_on_usb()) return v;
  if (s_chg_full_latched) return CHG_REG_V;
  if (v < CHG_CV_START_V) return v - CHG_CC_DROP_V;
  const float est = 2.0f * v - CHG_REG_V;   // CV モード（上の ■ の 2)）
  return (est > CHG_REG_V) ? CHG_REG_V : est;
}

// 充電中の残量 %。「いま USB を抜いたら出る %」に合わせる（上の ■ の 2')）。満充電ラッチの前は 99% まで。
int power_charging_percent() {
  if (s_chg_full_latched) return 100;
  const int pct = battery_percent(power_estimated_cell_voltage() - CHG_LOAD_DROP_V);
  return (pct > 99) ? 99 : pct;
}

// 残り時間の計算に使う進み具合 [%]。表示の % と同じ換算だが、上端は BAT_FULL_VOLTAGE ではなく CHG_REG_V（4.20V）。
// ★ CHG_LOAD_DROP_V を引くので、推定セル電圧が上限の CHG_REG_V でも 96% までしか上がらない（charge_progress_top()）。
// CHG_CC_MIN_PER_PCT・CHG_CV_MIN は 2026-11-13 まで表示と共通だったこの目盛りで実機に合わせてあるので、表示の目盛りを
// 動かしても残り時間が変わらないよう分けた。
static int charge_progress_pct(float cell_v) {
  return constrain((int)((cell_v - CHG_LOAD_DROP_V - BAT_ZERO_VOLTAGE) /
                         (CHG_REG_V - BAT_ZERO_VOLTAGE) * 100.0f), 0, 100);
}

// 推定セル電圧が上限（CHG_REG_V）のときの進み具合 [%]（約 96%）。CV の残り時間はここで 0 になるように割る。
static int charge_progress_top() {
  return charge_progress_pct(CHG_REG_V);
}

// CV に入るときの進み具合 [%]（約 68%）。charge_progress_pct() と同じ換算。
static int charge_cv_start_percent() {
  return charge_progress_pct(CHG_CV_START_V - CHG_CC_DROP_V);
}

// 満充電（ラッチ）までの残り時間を 2 つに分けて返す [分]。読むだけ（判断は charge_full_tick()）。
//   to_top: 電圧で見た上端（推定セル電圧が CHG_REG_V）まで。CC は 1.7 分/% ＋ CV の CHG_CV_MIN、CV は上端までを CHG_CV_MIN で
//   tail  : 上端から満充電ラッチまで（CHG_TAIL_MIN）。上端に着いたら（s_chg_tail_since_ms）そこから時間で数え下げる
// ★ 2026-11-25 までは tail が無く、上端（BATPWR 4.20V）で残り 1 分（max 16 分）に張り付いたまま 40 分以上かかっていた。
//   充電 IC が止める電圧は個体差（V_REG 4.168〜4.232V）と ADC の誤差で、実機の 2 台は 4.21・4.22V まで上がり、4.20V のあとも
//   絞られた電流で 30 分ほど充電が続く。さらにラッチは終止から 15 分ほど遅れる（上昇停止 20 分か −12mV・2 分を待つ）。
//   上端の手前でも tail を足しておくのは、上端に着いた瞬間に残り時間が跳ねないため。
// ★ 上端は平滑 BATPWR（s_chg_lp）で見るので、V_REG が 4.20V より低い個体は上端に着かず、ラッチまで「to_top の残り ＋ 45 分」で止まる。
static void charge_remaining_parts(int &to_top, int &tail) {
  if (s_chg_tail_since_ms != 0) {
    to_top = 0;
    const uint32_t el_min = (millis() - s_chg_tail_since_ms) / 60000UL;
    tail = (el_min >= (uint32_t)CHG_TAIL_MIN) ? 0 : (int)(CHG_TAIL_MIN - el_min);
    return;
  }
  tail = CHG_TAIL_MIN;
  const int pct = charge_progress_pct(power_estimated_cell_voltage());
  const int top = charge_progress_top();
  if (pct >= top) { to_top = 0; return; }   // 平滑値が上端に着く少し前（ピーク追跡の電圧は先に着く）
  const int cv_pct = charge_cv_start_percent();
  if (pct < cv_pct) {
    // CC フェーズ: CV に入るまで（303mA 充電で約 1.7 分/%）＋ CV の所要時間（CHG_CV_MIN）
    to_top = (int)((cv_pct - pct) * CHG_CC_MIN_PER_PCT + CHG_CV_MIN);
  } else {
    // CV フェーズ: CV に入ってから上端（約 96%）までを CHG_CV_MIN で（CV に入った瞬間は CC の式と連続）。
    // ★ 2026-11-13 まで 100% までで割っていて、届かない 96〜100% のぶん（約 15 分）が最後に残っていた（BUG-80）
    to_top = (int)((top - pct) * CHG_CV_MIN / (float)(top - cv_pct));
  }
}

int power_charging_remaining_min() {
  if (s_chg_full_latched) return 0;
  int to_top, tail;
  charge_remaining_parts(to_top, tail);
  // ★ 満充電ラッチ（charge_full_tick）が立つまでは 0 を返さない。0 は「FULL」と読まれる（充電ポップアップ）。
  //   tail を数え終わってもラッチがまだなら 1 分で待つ。
  const int rem = to_top + tail;
  return rem < 1 ? 1 : rem;
}

// 90%以上の確率で完了していると言える安全マージン込みの残り時間 [分]（充電ポップアップの括弧の中 "max"）。
// 熱ダレ（最大 1.3 倍の電流低下）は上端までの分だけに掛け、上端から先（tail）はそのまま足し、終わりのばらつき +15 分。
// ★ 2026-11-25 までは「残り × 1.3 ＋ 15」で、上端に着くと残り 1 分から max 16 分のまま 40 分以上止まっていた。
int power_charging_remaining_90_min() {
  if (s_chg_full_latched) return 0;
  int to_top, tail;
  charge_remaining_parts(to_top, tail);
  return (int)(to_top * 1.3f) + tail + 15;
}

// 満充電到達後、90%確実消灯目安（到達後 +20分）を達成したか
bool power_charging_full_cutoff_confirmed() {
  if (!s_chg_full_latched || s_chg_full_since_ms == 0) return false;
  return (millis() - s_chg_full_since_ms) >= 1200000UL; // 満充電到達から 20 分経過
}

// USB 通電からの経過時間 [秒]（SW OFF/ON でも USB が給電されている限り継続カウント）
// 意図して直さない（2026-11-14 の監査）: いまは呼び出し元が無い（残しておいて害なし）
uint32_t power_charging_elapsed_sec() {
  if (!usb_power_present() || s_usb_connected_ms == 0) return 0;
  return (millis() - s_usb_connected_ms) / 1000UL;
}

// GNSS のバックアップ電池（BT1 = MS621FE）が「あと何時間もつか」の推定（充電ポップアップの 2 行目 "Fast GPS if OFF < 36 hours" 等）。
// 推定は rtc_backup.cpp（通電した時間で足し、電源を切っていた時間で引く。起動時の時計の生死で引き戻す）。
// ★ 2026-11-08 までは今回の通電時間だけで "Low / Few-h / 1-2d / Ready" を出していたが、
//   README の BT1 の表（3 時間で約 1 日、満充電でも約 8 日）より楽観的だった（2 時間で「数週間」）。
const char* power_rtc_backup_status_str() {
  static char buf[32];   // 1 行まるごと（最長 26 文字）
  rtc_backup_format(buf, sizeof(buf));
  return buf;
}

// ボタン操作時に充電ポップアップを一時非表示（スヌーズ）にする
void power_charge_popup_snooze() {
  s_chg_popup_snooze_since = millis() ? millis() : 1;
}

// 地図画面で充電ポップアップを短押しで消したとき（.ino の shortPressCallback）。
// ふだんは 15 秒のスヌーズ。**受信のミラー中は USB を抜くまで出さない**（離陸前のボートで機体の画面に重なり続けないため）。
void power_charge_popup_dismiss() {
  power_charge_popup_snooze();
  if (link_mirror_active()) s_chg_popup_mirror_dismissed = true;
}

// 地図画面に充電ポップアップを表示すべきか
// 条件: USB接続中 ＆ SW ON ＆ 危険異常なし ＆ 地上静止中 ＆ リプレイ・デモでない ＆ スヌーズ時間外
// ★ **受信のミラー中も出す**（2026-11-23〜、ユーザー）。屋内で送信機と受信機を一緒に充電すると、受信機が電波を受けて
//   ミラーになり、充電の画面が出なかった。止まっているときだけ（追走中のボートは自機の GNSS で動いているので出ない）。
//   地図は機体の画面なので、描く側は 1 行目に "RX" を付けて受信機自身の充電だと分かるようにする（display_tft.cpp）。
//   ミラー中に短押しで消したら USB を抜くまで出さない（power_charge_popup_dismiss()）。
//   リプレイ・デモは自機の状態ではないので今までどおり出さない。
bool power_charge_popup_active() {
  const uint32_t now = millis();
  if (s_chg_popup_snooze_since != 0 && (now - s_chg_popup_snooze_since < CHG_POPUP_SNOOZE_MS)) return false;
  if (!usb_power_present() || power_sw_off_on_usb()) return false;
  if (s_replug) return false;   // 充電していないかもしれない（% と残り時間は意味が無い）。ヘッダーの REPLUG で知らせる
  if (power_overdischarge_latched() || s_fault || s_hot) return false;
  if (s_moving || getReplayMode() || is_demo_active()) return false;
  if (link_mirror_active() && s_chg_popup_mirror_dismissed) return false;
  return true;
}

// USB 充電中の状態・残量推定ロジックの妥当性検証ログ（docs/pons_charge_estimation.md §7）
// 後から log.txt を確認して以下の物理特性を検証・チューニングできるように記録する:
//  1) 開始/途中挿し時の電圧・残量・推定残り時間（CHG START）
//  2) 60 秒ごとの推移（電圧上昇カーブ、温度と熱ダレの関係、残り時間カウントダウン）
//  3) CV モード突入点（CHG_CV_START_V = 4.088V）の到達タイミング（CHG CV ENTER）
//  4) 満充電（FULL）判定の到達タイミング（CHG FULL）
//  5) USB 抜去時の IR ドロップ測定値（充電中電圧 - 抜去後開放電圧 = 実測 ΔV）（CHG UNPLUG）
static void charge_log_tick(uint32_t now) {
  static bool     s_chg_active            = false;
  static uint32_t s_last_periodic_log_ms  = 0;
  static bool     s_cv_logged             = false;
  // 意図して直さない（2026-11-14 の監査）: 同じ USB 接続の中で再充電して 2 回目の満充電になっても CHG FULL は 1 回だけ（ログの話）
  static bool     s_full_logged           = false;
  static float    s_last_chg_raw_v        = 0.0f;
  static int      s_last_chg_pct          = 0;
  static bool     s_unplug_pending        = false;
  static uint32_t s_unplug_ms             = 0;

  const bool charging_now = usb_power_present() && !power_sw_off_on_usb();

  // A) 充電開始（USB 接続 ＆ SW ON）
  if (charging_now) {
    s_unplug_pending = false; // 抜去待ち中の再接続はキャンセル
    if (!s_chg_active) {
      s_chg_active           = true;
      // ★ CV 突入・満充電を「記録済み」にした印は**新しい充電（USB を挿し直した）のときだけ**捨てる。
      //   USB を挿したまま SW を OFF→ON したときは通電時間を引き継ぐ（s_chg_start_ms を残す）ので、
      //   印も残さないと同じ充電の中で CHG CV ENTER / CHG FULL がもう一度出ていた（2026-11-10 まで）。
      if (s_chg_start_ms == 0) {
        s_chg_start_ms = now ? now : 1;
        s_cv_logged    = false;
        s_full_logged  = false;
      }
      s_last_periodic_log_ms = now;
      const float raw_v   = s_batt_v;
      const float cell_v  = power_estimated_cell_voltage();
      const int   pct     = power_charging_percent();
      const int   rem_m   = power_charging_remaining_min();
      const float vbus    = s_volt;
      const float temp    = get_airdata_ok() ? get_airdata_temperature() : 0.0f;
      enqueueTask(createLogSdfTask("CHG START: vbus=%.2fV raw=%.2fV cell=%.2fV soc=%d%% rem=%dm T=%.1fC",
                                   vbus, raw_v, cell_v, pct, rem_m, temp));
    }
  }

  // B) 充電中の状態追跡とログ
  if (s_chg_active) {
    if (charging_now) {
      s_last_chg_raw_v = s_batt_v;
      s_last_chg_pct   = power_charging_percent();

      const float raw_v  = s_batt_v;
      const float cell_v = power_estimated_cell_voltage();
      const int   pct    = s_last_chg_pct;
      const int   rem_m  = power_charging_remaining_min();
      const float temp   = get_airdata_ok() ? get_airdata_temperature() : 0.0f;

      // 1) CV 突入イベント（CHG_CV_START_V 到達）
      if (!s_cv_logged && raw_v >= CHG_CV_START_V) {
        s_cv_logged = true;
        const uint32_t elap_m = (now - s_chg_start_ms) / 60000UL;
        enqueueTask(createLogSdfTask("CHG CV ENTER: raw=%.2fV cell=%.2fV soc=%d%% rem=%dm t=%lum T=%.1fC",
                                     raw_v, cell_v, pct, rem_m, (unsigned long)elap_m, temp));
      }

      // 2) 満充電到達イベント
      if (!s_full_logged && (pct >= 100 || s_chg_full_latched)) {
        s_full_logged = true;
        const uint32_t elap_m = (now - s_chg_start_ms) / 60000UL;
        enqueueTask(createLogSdfTask("CHG FULL: raw=%.2fV cell=%.2fV t=%lum T=%.1fC",
                                     raw_v, cell_v, (unsigned long)elap_m, temp));
      }

      // 3) 60 秒ごとの定周期スナップショット
      if (now - s_last_periodic_log_ms >= 60000UL) {
        s_last_periodic_log_ms = now;
        const uint32_t elap_m = (now - s_chg_start_ms) / 60000UL;
        const char* mode = (pct >= 100 || s_chg_full_latched) ? "FULL" : (raw_v >= CHG_CV_START_V ? "CV" : "CC");
        enqueueTask(createLogSdfTask("CHG [%lum]: raw=%.2fV cell=%.2fV soc=%d%% rem=%dm %s T=%.1fC",
                                     (unsigned long)elap_m, raw_v, cell_v, pct, rem_m, mode, temp));
      }
    } else {
      // 充電状態から抜けた（USB 抜去、または SW OFF）
      s_chg_active = false;
      // USB 物理抜去時のみ満充電ラッチ解除と抜去過渡測定に入る（SW OFF のみなら状態を保持）
      if (!usb_power_present()) {
        s_chg_full_latched = false;
        if (s_chg_start_ms != 0 && now - s_chg_start_ms >= 5000UL) {
          s_unplug_pending = true;
          s_unplug_ms      = now;
        } else {
          s_chg_start_ms   = 0;
        }
      }
    }
  }

  // C) USB 抜去直後の実測 IR ドロップ測定（抜去後 750ms で過渡現象が落ち着いた瞬間にサンプリング）
  if (s_unplug_pending && !usb_power_present()) {
    if (now - s_unplug_ms >= 750UL) {
      s_unplug_pending = false;
      const float post_v = s_batt_v; // 抜去後の実測電池電圧（本体負荷接続時）
      const int   post_pct = battery_percent(post_v);
      const int   drop_mv = (int)lroundf((s_last_chg_raw_v - post_v) * 1000.0f);
      const uint32_t elap_m = (s_chg_start_ms != 0 && s_unplug_ms >= s_chg_start_ms) ? ((s_unplug_ms - s_chg_start_ms) / 60000UL) : 0UL;
      s_chg_start_ms = 0;
      enqueueTask(createLogSdfTask("CHG UNPLUG: chg=%.2fV(%d%%) post=%.2fV(%d%%) dV=%dmV t=%lum",
                                   s_last_chg_raw_v, s_last_chg_pct, post_v, post_pct, drop_mv, (unsigned long)elap_m));
    }
  }
}

