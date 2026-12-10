// ============================================================
// File    : display_pages.cpp
// Project : PONS v7 (Pilot Oriented Navigation System for HPA)
// Role    : 地上で見る詳細画面の描画（VARIO 1-2 / GNSS DETAIL 1-3 / CH SCAN /
//           IMU/ESKF 画面の入口の案内画像）。
//           display_tft.cpp から分けただけで、役割は同じ「描画だけ」。
//           判断や発報は置かない（CLAUDE.md の約束）。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/11/07
// ============================================================
//
// ★ **スプライトとフォントは display_tft.cpp のものを借りている**
//   （`backscreen` / `header_footer` / `tft`。宣言は display_tft.h）。
//   新しいスプライトをここで作らないこと — 画面は 1 枚しかないので、
//   同じ領域を 2 つのスプライトから push すると描き合いになる。
// ★ ここに置くのは「地上で見る画面」だけ。飛行中の地図・ヘッダ・フッタと
//   無線のオーバーレイは display_tft.cpp に残してある（飛行中に効くものを
//   1 ファイルにまとめておきたいため）。
//
#include <cstring>

#include "settings.h"
#include "display_tft.h"
#include "src/flashdata/link_icons.h"
#include "attitude.h"
#include "tas.h"         // 推定 IAS* の案内（曲線の画面）
#include "link.h"
#include "e220.h"
#include "gnss.h"
#include "mysd.h"
#include "src/navdata.h"
#include "src/flashdata/font_data.h"
#include "src/sound.h"
#include "src/button.h"
#include "airdata.h"
#include "imu.h"
#include "src/imu_sensor.h"
#include "src/vectormap.h"
#include "src/flashdata/imu_guide_data.h"
#include "src/flashdata/tas_guide_data.h"
#include "TFT_eSPI/CopySetupFile_TFT_eSPI.h"


// 全画面の案内画像を 1 枚出す（IMU の案内と推定 IAS* の案内で共用）。
// 画像は FLASH にある（メモリマップされているので pushImage にそのまま渡せる）。
// スプライトは通さない（240x320 は backscreen より大きく、RAM に写す理由も無い）。
// ★ 一度に送らず 40 行ずつに分け、合間に IMU を引き取る（CLAUDE.md「IMU の読み出しを
//   飢えさせない」）。1 枚 150KB を FLASH から読んで送るので、まとめて送ると
//   SCH16T の 4ms の読み出し間隔をまたぐ。
static void push_guide_image(const uint16_t *img, int w, int h) {
  const int STRIP = 40;
  // 生成物は素の RGB565 値。pushImage() は既定で色バイトを入れ替えて送るので、
  // ここだけ true にして戻す（起動画面のロゴと同じ。display_tft.cpp）。
  tft.setSwapBytes(true);
  for (int y = 0; y < h; y += STRIP) {
    const int rows = (h - y < STRIP) ? h - y : STRIP;
    tft.pushImage(0, y, w, rows, img + y * w);
    imu_service_if_due();
  }
  tft.setSwapBytes(false);
}

// IMU / ESKF 画面の入口の案内（GPS_TFT_map.ino の imu_guide_*）。全画面の画像を 1 枚出すだけ。
void draw_imu_guide(int page) {
  if (page < 0 || page >= IMU_GUIDE_PAGES) return;
  push_guide_image(IMU_GUIDE_DATA[page], IMU_GUIDE_W, IMU_GUIDE_H);
}

// 推定 IAS* の案内の最終ページ。横軸は APPLY 基準の平均迎角 [度]、縦軸は推定 IAS* [m/s]。
// 青い丸は実際に使った平均迎角と IAS*。上下限で張り付く所は灰色。
// 枠線の三角形は、経路角補正前の瞬時ピッチと平均ピッチを曲線に当てはめた参考点。
// ★ いまの係数（settings.txt の airspeed_*）で描くので、係数を確かめる画面にもなる。
// ★ 自機の値だけを描く。地上で設定するときの画面なので、ミラー中でも受信機自身の IMU。
//   本体に日本語フォントが無いので英字のラベルだけ。説明は前の画像と音声。
static void draw_tas_curve() {
  // 自機の現在値（ヘッダー右上の実表示プレビューと曲線・下部の数値で共用）
  float tas = 0.0f, alpha = 0.0f; bool tas_c = false;
  const bool tas_ok = attitude_get_tas(tas, tas_c, &alpha);
  const float pitch_avg = attitude_get_pitch_avg_deg();

  // ---- 見出し + 右上に本番と同じ IAS* 表示 ----
  // 飛行中の実際の見た目（青箱 / 上下限クランプ時のグレー箱）を地上で傾けながら確認できるよう、
  // draw_header() と同じ draw_header_tas() で右上に描く（高さ 50px）。
  const int mtvx = SCREEN_WIDTH - 111;
  header_footer.fillScreen(COLOR_WHITE);
  header_footer.setTextWrap(false);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(4, 6);
  header_footer.print("IAS* curve");
  header_footer.setCursor(4, 26);
  constexpr int page_count = TAS_GUIDE_PAGES + 1;
  header_footer.printf("%d/%d", page_count, page_count);
  header_footer.drawFastVLine(mtvx, 0, HEADERFOOTER_HEIGHT, COLOR_GRAY);
  draw_header_tas(mtvx, !tas_ok ? HDR_TAS_UNAVAILABLE : (tas_c ? HDR_TAS_CLAMP : HDR_TAS), tas_ok ? tas : NAN);
  header_footer.drawFastHLine(0, HEADERFOOTER_HEIGHT - 1, SCREEN_WIDTH, COLOR_BLACK);
  header_footer.pushSprite(0, 0);

  // ---- 曲線 ----
  backscreen.fillScreen(COLOR_WHITE);
  backscreen.unloadFont();
  backscreen.setTextSize(1);
  const float XMIN = -6.0f, XMAX = 10.0f;            // 平均迎角 [度]
  const float vlo = attitude_get_airspeed_min(), vhi = attitude_get_airspeed_max();
  float ymin = floorf(fminf(vlo, vhi)) - 1.0f;
  float ymax = ceilf(fmaxf(vlo, vhi)) + 1.0f;
  if (ymax - ymin < 2.0f) ymax = ymin + 2.0f;
  const int X0 = 30, X1 = 232, Y0 = 16, Y1 = 164;    // 描く範囲（backscreen 内。ヘッダ 50px + フッタ 40px の間 230px に収める）
  auto px = [&](float th) { return X0 + (int)lroundf((th - XMIN) / (XMAX - XMIN) * (X1 - X0)); };
  auto py = [&](float v)  { return Y1 - (int)lroundf((v - ymin) / (ymax - ymin) * (Y1 - Y0)); };

  // 目盛り（2 度ごと・1 m/s ごと）
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  for (int th = (int)XMIN; th <= (int)XMAX; th += 2) {
    const int x = px((float)th);
    backscreen.drawFastVLine(x, Y0, Y1 - Y0, th == 0 ? COLOR_GRAY : TFT_LIGHTGREY);
    char b[6];
    snprintf(b, sizeof(b), th == 0 ? "0" : "%+d", th);
    backscreen.setCursor(x - (int)strlen(b) * 3, Y1 + 4);
    backscreen.print(b);
  }
  for (int v = (int)ceilf(ymin); v <= (int)floorf(ymax); v++) {
    const int y = py((float)v);
    backscreen.drawFastHLine(X0, y, X1 - X0, TFT_LIGHTGREY);
    backscreen.setCursor(X0 - 16, y - 3);
    backscreen.printf("%2d", v);
  }
  backscreen.setCursor(2, 2);
  backscreen.print("m/s");
  const int axis_label_x = (X0 + X1 - AVERAGE_ALPHA_LABEL_WIDTH - backscreen.textWidth(" [deg]")) / 2;
  draw_average_alpha_label(axis_label_x, Y1 + 11, COLOR_GRAY);
  backscreen.setCursor(axis_label_x + AVERAGE_ALPHA_LABEL_WIDTH, Y1 + 15);
  backscreen.print(" [deg]");

  // 上下限（点線）
  const float lims[2] = {vlo, vhi};
  const char* const limname[2] = {"min", "max"};
  for (int k = 0; k < 2; k++) {
    const int y = py(lims[k]);
    for (int x = X0; x < X1; x += 6) backscreen.drawFastHLine(x, y, 3, COLOR_GRAY);
    char b[12];
    snprintf(b, sizeof(b), "%s %.1f", limname[k], lims[k]);
    backscreen.setCursor(k == 0 ? X0 + 4 : X1 - (int)strlen(b) * 6 - 2, y + (k == 0 ? 3 : -10));
    backscreen.print(b);
  }

  // 曲線。張り付いている所は灰色（推定ではなく端の値）
  int prev_x = -1, prev_y = 0;
  for (int x = X0; x <= X1; x++) {
    const float th = XMIN + (float)(x - X0) * (XMAX - XMIN) / (float)(X1 - X0);
    bool c = false;
    const int y = py(attitude_airspeed_from_pitch(th, &c));
    if (prev_x >= 0) {
      const uint16_t col = c ? COLOR_GRAY : COLOR_BLUE;
      backscreen.drawLine(prev_x, prev_y,     x, y,     col);
      backscreen.drawLine(prev_x, prev_y + 1, x, y + 1, col);
    }
    prev_x = x; prev_y = y;
  }

  // 補正済みの平均迎角と IAS*
  if (tas_ok && alpha >= XMIN && alpha <= XMAX) {
    const int cx = px(alpha), cy = py(tas);
    for (int y = cy; y < Y1; y += 4) backscreen.drawPixel(cx, y, COLOR_BLUE);   // 横軸へ
    for (int x = X0; x < cx; x += 4) backscreen.drawPixel(x, cy, COLOR_BLUE);   // 縦軸へ
    backscreen.fillCircle(cx, cy, 6, tas_c ? COLOR_GRAY : COLOR_BLUE);
  }
  auto draw_pitch_marker = [&](int x, int y, int direction, uint16_t color) {
    backscreen.drawTriangle(x, y + direction * 7,
                            x - 6, y - direction * 4,
                            x + 6, y - direction * 4, color);
  };
  auto draw_pitch_point = [&](float pitch, int direction, uint16_t color) {
    if (pitch >= XMIN && pitch <= XMAX)
      draw_pitch_marker(px(pitch), py(attitude_airspeed_from_pitch(pitch)), direction, color);
  };
  if (get_imu_ok() && attitude_get_rpy_enabled() && attitude_ready()) {
    float roll, pitch, yaw;
    attitude_get_euler(roll, pitch, yaw);
    draw_pitch_point(pitch, -1, COLOR_BLACK);
    if (attitude_pitch_avg_valid())
      draw_pitch_point(pitch_avg, 1, COLOR_ORANGE);
  }

  // 凡例（右上）
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.fillCircle(186, 6, 4, COLOR_BLUE);
  backscreen.setCursor(194, 3);  backscreen.print("10s avg");

  // いまの値（大きい枠に出る値）
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  draw_pitch_marker(92, 7, -1, COLOR_BLACK);
  backscreen.drawString("P", 102, 0);
  draw_pitch_marker(133, 7, 1, COLOR_ORANGE);
  draw_average_pitch_label(143, 0, COLOR_BLACK);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  const int ly = 198;
  draw_average_alpha_label(4, ly, COLOR_BLACK);
  backscreen.setCursor(124, ly);  backscreen.print("IAS*");
  backscreen.setCursor(212, ly);  backscreen.print("m/s");
  backscreen.loadFont(NM_FONT_MEDIUM);   // Arial_Black22: 数字と +-. だけ
  backscreen.setTextColor(tas_ok ? COLOR_BLUE : COLOR_GRAY, COLOR_WHITE);
  char b[10];
  if (tas_ok) snprintf(b, sizeof(b), "%+.1f", alpha); else snprintf(b, sizeof(b), "--");
  backscreen.setCursor(4 + AVERAGE_ALPHA_LABEL_WIDTH + 4, ly - 4);  backscreen.print(b);
  if (tas_ok) snprintf(b, sizeof(b), "%.1f", tas);  else snprintf(b, sizeof(b), "--");
  backscreen.setTextColor(!tas_ok || tas_c ? COLOR_GRAY : COLOR_BLUE, COLOR_WHITE);
  backscreen.setCursor(158, ly - 4); backscreen.print(b);
  backscreen.unloadFont();
  // 同じ平均ピッチと補正後の平均迎角の差から、実際に引いた経路角を表示する。
  backscreen.setTextColor(tas_ok ? COLOR_BLACK : COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(4, ly + 22);
  if (tas_ok) backscreen.printf("Gamma %+.1f deg", pitch_avg - alpha);
  else        backscreen.print("Gamma --");
  // フッター帯（y=280〜）に重なる下 10px は送らない（毎フレーム白で上書き→描き直しによるチラつき防止）
  backscreen.pushSprite(0, HEADERFOOTER_HEIGHT, 0, 0, SCREEN_WIDTH, SCREEN_HEIGHT - 40 - HEADERFOOTER_HEIGHT);

  // ---- いまの係数と、抜け方 ----
  header_footer.fillScreen(COLOR_WHITE);
  header_footer.unloadFont();      // 係数の行は内蔵フォントの最小サイズ（AA_FONT_SMALL では 240px に入らない）
  header_footer.setTextSize(1);
  header_footer.setTextColor(COLOR_GRAY, COLOR_WHITE);
  header_footer.setCursor(4, 4);
  header_footer.printf("V0 %.2f  K %.1f  min %.2f  max %.2f",
                       attitude_get_airspeed_v0(), attitude_get_airspeed_k(), vlo, vhi);
  header_footer.setCursor(4, 24);
  header_footer.printf("Weight %.2f kg", attitude_get_airspeed_weight_kg());
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
  const char* back = "Press: back >";
  header_footer.setCursor(SCREEN_WIDTH - 4 - header_footer.textWidth(back), 20);
  header_footer.print(back);
  // ★ AA_FONT_SMALL のまま抜ける（ここで unloadFont() すると次の画面の見出しが内蔵フォントになる。display_tft.h）
  header_footer.pushSprite(0, SCREEN_HEIGHT - 40);
}

// 推定 IAS* の案内（GPS_TFT_map.ino の tas_guide_*）。画像を順に表示し、最後に曲線を描く。
void draw_tas_guide(int page) {
  if (page >= 0 && page < TAS_GUIDE_PAGES) {
    push_guide_image(TAS_GUIDE_DATA[page], TAS_GUIDE_W, TAS_GUIDE_H);
  } else if (page == TAS_GUIDE_PAGES) {
    draw_tas_curve();
  }
}


// スカイプロット（円形の衛星配置図）の中心と、地平線（仰角 0°）の円の半径。
// 仰角 30° / 60° のリングも衛星の位置もこれで決める。
// ★ 1.02 までは衛星だけ別の中心（10px 左）と半径（X 110 / Y 100）で描いていて、
//   リングと位置が合っていなかった（仰角 30° の衛星が 30° のリングの内側に出る）。
static const int SKY_CX = 120;
static const int SKY_CY = 120;
static const int SKY_R  = 118;

// 仰角 → 中心からの距離。90°（天頂）→ 中心、0°（水平）→ 外周。
// 地平線より下（負の仰角）も外周に置く（円の外へはみ出さない）。
static float skyplot_r(float elevation) {
  elevation = constrain(elevation, 0.0f, 90.0f);
  return SKY_R * (1.0f - elevation / 90.0f);
}

// 方位は真北 0° から時計回り（UBX NAV-SAT の azim）。画面の上が N、右が E。
// ★ 1.02 までは sin と cos が入れ替わっていて、北 0° の衛星が E の位置に、
//   東 90° の衛星が N の位置に出ていた（北東–南西の線について鏡写し）。
static int skyplot_x(float azimuth, float elevation) {
  return SKY_CX + (int)lroundf(sinf(radians(azimuth)) * skyplot_r(elevation));
}
static int skyplot_y(float azimuth, float elevation) {
  return SKY_CY - (int)lroundf(cosf(radians(azimuth)) * skyplot_r(elevation));
}

// 星座ごとの色（星座図・フッター・ヘッダーの凡例で同じ）。
static uint16_t sat_color(int satelliteType) {
  switch (satelliteType) {
    case SATELLITE_TYPE_QZSS:    return COLOR_RED;
    case SATELLITE_TYPE_GPS:     return COLOR_CYAN;
    case SATELLITE_TYPE_GLONASS: return COLOR_GREEN;
    case SATELLITE_TYPE_GALILEO: return COLOR_BLUE;
    case SATELLITE_TYPE_BEIDOU:  return COLOR_ORANGE;
    case SATELLITE_TYPE_SBAS:    return COLOR_MAGENTA;   // 補強信号（MSAS・GAGAN など）。測位の衛星ではない
    default:                     return COLOR_GRAY;
  }
}

// VARIO 1/2: センサー接続状況 + VSI 全比較 + MS5611 + GNSS 垂直。
// ★ 画面の用意（ヘッダ・backscreen・フォント）は draw_variodetail() が済ませている。
static void draw_vario_page1() {
  int y = 2;
  const int line_height = 12;
  const int nextcolumn_height = 14;
  // ---- Page 1: センサー接続状況 + VSI 全比較 + MS5611 + GNSS 垂直 ----

  // センサー接続状況
  // ★ ここだけは**この装置**のハードウェアの話（ミラー中も自機）。
  //   下の GNSS / KF / 気圧はミラーされるので、混同しないよう見出しで区別する。
  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.print(link_mirror_active() ? "-- Sensor Status (RX unit) --"
                                        : "-- Sensor Status --");
  y += line_height;

  // MS5611 と SCH16T を 1 行にまとめる
  backscreen.setCursor(2, y);
  backscreen.setTextColor(get_airdata_ok() ? COLOR_GREEN : COLOR_RED, COLOR_WHITE);
  backscreen.printf("MS5611:%s", get_airdata_ok() ? "OK" : "NG");
  backscreen.setCursor(84, y);
  backscreen.setTextColor(get_imu_ok() ? COLOR_GREEN : COLOR_RED, COLOR_WHITE);
  backscreen.printf("%s:%s", imu_sensor_name(), get_imu_ok() ? "OK" : "NG");
  y += line_height;

  // GNSS fix 状態
  // ★ **fixtype はリンクに載っていない**（運んでいるのは fixOK / numsat / hAcc）。
  //   ミラー中に自機の fixtype で 3D 判定すると、**機体が NOFIX でもボートが
  //   3D なら「3D-OK」と出る**。分からないものは `--` にする。
  const bool _mirror = link_mirror_active();
  bool _gnssAny = get_gnss_fixok();
  bool _gnss3d  = _gnssAny && !_mirror && get_gnss_fixtype() >= 3;
  backscreen.setCursor(2, y);
  backscreen.setTextColor(_gnssAny ? (_gnss3d || _mirror ? COLOR_GREEN : COLOR_ORANGE)
                                   : COLOR_RED, COLOR_WHITE);
  if (_mirror)
    backscreen.printf("GNSS:%s fix=-- %dsats",
      _gnssAny ? "FIX" : "NOFIX", get_gnss_numsat());
  else
    backscreen.printf("GNSS:%s fix=%d %dsats",
      _gnss3d ? "3D-OK" : _gnssAny ? "2D" : "NOFIX",
      get_gnss_fixtype(), get_gnss_numsat());
  y += line_height; 

  // 動作モード（GNSS VSI 融合状況を含む）
  // ★ GNSS の上下の速度は 2026-11-12〜11-17 は KF に入れていなかった（settings.h の KF_GNSS_VEL_ENABLED。11-18〜 条件つきで入れる）。
  //   GNSS の高度で気圧の基準を直す処理は V/S の材料ではないので「+GNSS」とは書かない。「+GNSS」は実際に入れているとき
  //   （imu_gnss_vsi_active()。最後に入れてから 2 秒以内）だけ。条件を満たさない測位（衛星数・sAcc・vAcc・残差）は入れていない。
  const bool _gnss_in_kf = (KF_GNSS_VEL_ENABLED != 0) && !_mirror && imu_gnss_vsi_active();
  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  if (_mirror) {
    // ★ 送信機がどのセンサーを融合しているかは電波から完全には分からない。
    //   分かるのは IMU の生死だけ（LINK_ST_IMU_ERROR）。MS5611 の状態を
    //   運ぶビットは無い（あっても電波の 32 バイトの枠を増やす価値は無い）。
    backscreen.printf("KF: sender (IMU %s)",
      (link_sender_status() & LINK_ST_IMU_ERROR) ? "NG" : "OK");
  }
  else if (get_imu_ok() && get_airdata_ok() && _gnss_in_kf) backscreen.print("KF: Baro+IMU+GNSS");
  else if (get_imu_ok() && get_airdata_ok())              backscreen.print("KF: Baro+IMU");
  else if (get_airdata_ok() && _gnss_in_kf)              backscreen.print("KF: Baro+GNSS");
  else if (get_airdata_ok())                              backscreen.print("KF: Baro only");
  else if (get_imu_ok())                                  backscreen.printf("Mode: %s only", imu_sensor_name());
  else                                                     backscreen.print("Mode: No sensors");
  y += nextcolumn_height;

  // VSI 全比較（Baro / GNSS / KF）
  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.print("-- VSI Comparison --");
  y += line_height;

  if (get_airdata_ok()) {
    float baro_vsi = get_airdata_vspeed();

    backscreen.setCursor(2, y);
    backscreen.setTextColor((baro_vsi > 0.1f) ? COLOR_GREEN : (baro_vsi < -0.1f) ? COLOR_RED : COLOR_BLACK, COLOR_WHITE);
    // ★ 気圧 V/S と気圧高度は**リンクに載っていない**（運んでいるのは気圧そのもの）。
    //   下の KF 行はミラーされるので、並べると機体の値に見える。(RX) を付ける。
    backscreen.printf(_mirror ? "Baro(RX):%+.2fm/s Alt:%.1fm"
                              : "Baro:%+.2fm/s  Alt:%.1fm",
                      baro_vsi, get_airdata_altitude());
    y += line_height;

    // GNSS VSI — sAcc ゲート状態を色で示す
    // ★ この行は**丸ごと自機の値**（veld も sAcc もリンクに載っていない）。
    //   上下の Baro / KF はミラーされるので、ミラー中に数字を出すと
    //   機体の GNSS 昇降率に見える。gnss_acc_unknown() のコメント参照。
    float _gnss_vsi = get_gnss_veld_mps();
    float _sacc_now = get_gnss_sacc_mmps() / 1000.0f;
    backscreen.setCursor(2, y);
#if KF_GNSS_VEL_ENABLED
    // 入れる条件は imu.cpp の imu_gnss_vsi_gate() を読む（条件を書き写さない）
    bool  _gate_ok  = imu_gnss_vsi_gate(_gnss3d, get_gnss_numsat(), _sacc_now,
                                        get_gnss_vacc_mm() / 1000.0f) == GVSI_OK;
    backscreen.setTextColor(gnss_acc_unknown() ? COLOR_GRAY
                          : _gate_ok ? COLOR_BLACK : COLOR_GRAY, COLOR_WHITE);
    if (gnss_acc_unknown()) backscreen.printf("GNSS:  --     %s", gnss_acc_unknown_note());
    else backscreen.printf("GNSS:%+.2fm/s %s", _gnss_vsi, _gate_ok ? "[KF]" : "[--]");
#else
    // 比べるために数字だけ出す（KF には入っていない）
    (void)_sacc_now;
    backscreen.setTextColor(gnss_acc_unknown() || !_gnss3d ? COLOR_GRAY : COLOR_BLACK, COLOR_WHITE);
    if (gnss_acc_unknown()) backscreen.printf("GNSS:  --     %s", gnss_acc_unknown_note());
    else backscreen.printf("GNSS:%+.2fm/s (not in KF)", _gnss_vsi);
#endif
    y += line_height;

    // KF VSI（IMU なし時は気圧だけの KF から出力。KF_GNSS_VEL_ENABLED = 1 なら GNSS 速度も）
    float kf_vsi = get_imu_vspeed();
    backscreen.setCursor(2, y);
    backscreen.setTextColor((kf_vsi > 0.1f) ? COLOR_GREEN : (kf_vsi < -0.1f) ? COLOR_RED : COLOR_BLACK, COLOR_WHITE);
    backscreen.printf("KF  :%+.2fm/s", kf_vsi);
    y += nextcolumn_height;

    // 高度 KF まとめ（各センサーと KF MSL 出力を一覧表示）
    backscreen.setCursor(2, y);
    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    backscreen.print("-- Altitude KF (MSL) --");
    y += line_height;

    // 現在の気圧・気温 ＋ 起動時の基準気圧
    backscreen.setCursor(2, y);
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    // ★ get_airdata_pressure() はミラーされるが気温はされない。**同じ行で
    //   出どころが混ざっていた**ので、ここは _raw（必ず自機）で揃える。
    //   機体の気圧は下の GNSS/KF 高度から読める。
    backscreen.printf(_mirror ? "Pres(RX):%.1fhPa Temp:%.1fC"
                              : "Pres:%.1fhPa Temp:%.1fC",
                      get_airdata_pressure_raw(), get_airdata_temperature());
    y += line_height;

    // 起動時の気圧（これを 0m 基準に使用）と起動地のISA絶対高度
    backscreen.setCursor(2, y);
    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    // 起動時の基準は受信機自身のもの（ミラーされない）なので、ミラー中は (RX) を付ける（上の Pres と同じ）
    backscreen.printf(_mirror ? "GND(RX):%.1fhPa ISA:%.1fm" : "GND:%.1fhPa ISA:%.1fm",
                      get_airdata_ground_pressure(), get_airdata_ground_altitude());
    y += line_height;

    // GNSS MSL 高度と KF MSL 高度（gnss_kf_offset 確定後は GNSS に収束）
    // ★ ミラー中の KF 高度は**機体の** MSL なので、受信機自身のオフセットが決まったかでは判断しない
    //   （受信機が屋根の下で fix していないと、機体の高度に "(-)" が付いていた。2026-11-10 まで）。
    //   機体のオフセットは電波に載っていないので、機体の fix と KF 高度が届いているかで代える。
    const bool kf_alt_ok = _mirror ? link_has_value(RHAVE_KFALT)
                                   : !getReplayMode() || replay_has_value(RHAVE_KFALT);
    bool _msl_ready = _mirror ? (link_get_fix_ok() && kf_alt_ok)
                              : get_imu_gnss_offset_ready();
    float _kf_msl   = get_imu_altitude_msl();
    float _gnss_msl = get_gnss_altitude();
    backscreen.setCursor(2, y);
    backscreen.setTextColor(_msl_ready ? COLOR_BLACK : COLOR_GRAY, COLOR_WHITE);
    if (kf_alt_ok) backscreen.printf("GNSS:%.1fm  KF:%.1fm%s", _gnss_msl, _kf_msl, _msl_ready ? "" : "(-)");
    else           backscreen.printf("GNSS:%.1fm  KF:--", _gnss_msl);
    y += line_height;

    // B.S.L. = MSL - ELEVATION_GEOID_OFFSET_M（琵琶湖面 0m 基準）
    float _kf_bsl   = _kf_msl   - ELEVATION_GEOID_OFFSET_M;
    float _gnss_bsl = _gnss_msl - ELEVATION_GEOID_OFFSET_M;
    backscreen.setCursor(2, y);
    backscreen.setTextColor(_msl_ready ? COLOR_BLACK : COLOR_GRAY, COLOR_WHITE);
    if (kf_alt_ok) backscreen.printf("BSL GNSS:%.1fm KF:%.1fm", _gnss_bsl, _kf_bsl);
    else           backscreen.printf("BSL GNSS:%.1fm KF:--", _gnss_bsl);
    y += nextcolumn_height;

  } else {
    backscreen.setCursor(2, y);
    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
    backscreen.print("MS5611: no data");
    y += nextcolumn_height;
  }

  // GNSS 垂直詳細
  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.print("-- GNSS Vertical --");
  y += line_height;

  float vacc_m   = get_gnss_vacc_mm()   / 1000.0f;
  float sacc_mps = get_gnss_sacc_mmps() / 1000.0f;
  float gnss_alt = get_gnss_altitude();
  float r_vel    = sacc_mps * sacc_mps * GNSS_VSI_R_SCALE;
  if (r_vel < 0.001f) r_vel = 0.001f;  // 下限クランプ（imu.cpp と同じ）
  bool  _sacc_ok = sacc_mps < GNSS_VSI_SACC_MAX_MPS;

  backscreen.setCursor(2, y);
  if (gnss_acc_unknown()) {
    // ★ Alt はミラーされているのに sAcc/vAcc は送られてこない。並べると
    //   受信機自身の値が機体の値として読まれる（gnss_acc_unknown() 参照）。
    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    backscreen.printf("sAcc/vAcc: -- %s", gnss_acc_unknown_note());
    y += line_height;
    backscreen.setCursor(2, y);
    backscreen.printf("R_vel: --      Alt:%.1fm(MSL)", gnss_alt);
  } else {
#if KF_GNSS_VEL_ENABLED
    backscreen.setTextColor(_sacc_ok ? (sacc_mps > GNSS_VSI_SACC_MAX_MPS * 0.7f ? COLOR_ORANGE : COLOR_BLACK)
                                     : COLOR_RED, COLOR_WHITE);
    backscreen.printf("sAcc:%.3fm/s(<%.1f)%s  vAcc:%.2fm",
      sacc_mps, GNSS_VSI_SACC_MAX_MPS, _sacc_ok ? "OK" : "NG", vacc_m);
    y += line_height;
    backscreen.setCursor(2, y);
    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    backscreen.printf("R_vel:%.4fm2  Alt:%.1fm(MSL)", r_vel, gnss_alt);
#else
    // velD は KF に入れていないので、sAcc のゲートと R_vel は出さない（vAcc は高度の補正が使う）
    (void)r_vel; (void)_sacc_ok;
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    backscreen.printf("sAcc:%.3fm/s  vAcc:%.2fm", sacc_mps, vacc_m);
    y += line_height;
    backscreen.setCursor(2, y);
    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    backscreen.printf("Alt:%.1fm(MSL)", gnss_alt);
#endif
  }
  y += line_height;

  // ★ ミラー中は出さない。gnss_alt は機体、get_airdata_altitude() は自機なので
  //   **引き算そのものに意味が無い**（ボートと機体の高度差でもない）。
  if (get_airdata_ok() && !_mirror) {
    float dalt = gnss_alt - get_airdata_altitude();
    backscreen.setCursor(2, y);
    backscreen.setTextColor(fabsf(dalt) < 20.0f ? COLOR_BLACK : COLOR_ORANGE, COLOR_WHITE);
    backscreen.printf("AltDiff:%+.1fm(GNSS-Baro)", dalt);
    y += line_height;
  }

  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  if (_mirror)   // fixtype はリンクに載っていない（上の GNSS fix 行と同じ理由）
    backscreen.printf("fix=-- gnssOK=%s sats=%d",
      get_gnss_fixok() ? "Y" : "N", get_gnss_numsat());
  else
    backscreen.printf("fix=%d gnssOK=%s sats=%d",
      get_gnss_fixtype(), get_gnss_fixok() ? "Y" : "N", get_gnss_numsat());

}

// VARIO 2/2: IMU と Kalman filter の状態。
static void draw_vario_page2() {
  int y = 2;
  const int line_height = 12;
  const int nextcolumn_height = 14;
  // ---- Page 2: IMU データ + Kalman 設定 + GNSS VSI 融合 ----

  // ★ このページは**丸ごとこの装置の IMU と KF の内部**。ミラー中も自機の値を
  //   出す（KF MSL/VSI も _raw を使う）。地図画面が機体を出している流れで
  //   読むので、節見出しに (RX) を付けて区別する。
  // ★ **行を足して断るのはやめた。** このページは下端 224/240px まで使っており、
  //   1 行（12px）足すと最終行の "KF: Active" が切れる。見出しなら 0 行で済む。
  const bool _mirror2 = link_mirror_active();
  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.printf(_mirror2 ? "-- %s IMU (RX) --" : "-- %s IMU --", imu_sensor_name());
  y += line_height;

  if (get_imu_ok()) {
    // 生ジャイロ・加速度の受信レート。250Hz 付近が正常（最小推奨 150Hz）。
    backscreen.setCursor(2, y);
    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    backscreen.printf("GYR:%.1fHz ACC:%.1fHz", get_imu_gyro_hz(), get_imu_accel_hz());
    y += line_height;

    float az = get_imu_az();
    backscreen.setCursor(2, y);
    backscreen.setTextColor((az > 0.2f) ? COLOR_GREEN : (az < -0.2f) ? COLOR_RED : COLOR_BLACK, COLOR_WHITE);
    backscreen.printf("VertAccel:%+.3fm/s2", az);
    y += line_height;

    backscreen.setCursor(2, y);
    backscreen.setTextColor(get_imu_gnss_offset_ready() ? COLOR_BLACK : COLOR_GRAY, COLOR_WHITE);
    // ★ _raw（必ず自機）を使う。この節の他の行（レート・VertAccel）は
    //   自機しか出しようがないので、ここだけミラー値にすると
    //   **同じ枠の中で出どころが混ざる**。
    backscreen.printf("KF MSL:%.1fm  VSI:%+.2fm/s",
                      get_imu_altitude_msl_raw(), get_imu_vspeed_raw());
    y += nextcolumn_height;

  } else {
    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
    backscreen.setCursor(2, y);
    backscreen.printf("%s not connected.", imu_sensor_name());
    y += line_height;
    if (get_airdata_ok()) {
      backscreen.setCursor(2, y);
      backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
      backscreen.printf("Baro VSI:%+.2fm/s (only)", get_airdata_vspeed());
      y += line_height;
    }
    y += 3;
  }

  // Kalman フィルター設定
  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.print("-- Kalman Config --");
  y += line_height;

  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.printf("Q_vel:%.4f  Q_bias:%.4f", get_imu_kf_q_vel(), get_imu_kf_q_bias());
  y += line_height;

  backscreen.setCursor(2, y);
  backscreen.printf("R_baro:%.4fm2", get_imu_kf_R());
  y += line_height;

  {
    float _ha   = get_imu_horiz_accel();
    float _qeff = get_imu_kf_q_vel() + KF_HORIZ_ACCEL_GAIN * _ha * _ha;
    backscreen.setCursor(2, y);
    // Q_vel_eff が基準値より大きいとき（水平加速中）はオレンジで強調
    backscreen.setTextColor(_ha > 1.0f ? COLOR_ORANGE : COLOR_BLACK, COLOR_WHITE);
    backscreen.printf("HorizA:%.2f gain:%.3f Q_eff:%.4f", _ha, KF_HORIZ_ACCEL_GAIN, _qeff);
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  }
  y += nextcolumn_height;

  // GNSS VSI KF セクション
  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.print(_mirror2 ? "-- GNSS VSI Fusion (RX) --" : "-- GNSS VSI Fusion --");
  y += line_height;

#if !KF_GNSS_VEL_ENABLED
  // ★ 2026-11-12〜 GNSS の上下の速度は KF に入れていない（settings.h の KF_GNSS_VEL_ENABLED）。
  //   ゲートや R_vel を出すと効いているように読めるので、切ってあることだけ出す。
  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.print("Off: GNSS velD not used for V/S");
  y += line_height;
#else
  backscreen.setCursor(2, y);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.printf("Gate:sv>=%d sAcc<%.1f vAcc<%.0fm", GNSS_VSI_MIN_SATS, GNSS_VSI_SACC_MAX_MPS, GNSS_VSI_VACC_MAX_M);
  y += line_height;

  float _sacc_mps = get_gnss_sacc_mmps() / 1000.0f;
  float _r_vel    = _sacc_mps * _sacc_mps * GNSS_VSI_R_SCALE;
  if (_r_vel < 0.001f) _r_vel = 0.001f;  // 下限クランプ（imu.cpp と同じ）

  backscreen.setCursor(2, y);
  // sAcc が閾値に近づくとオレンジ、超えると赤で警告
  backscreen.setTextColor(gnss_acc_unknown() ? COLOR_GRAY
                        : _sacc_mps < GNSS_VSI_SACC_MAX_MPS * 0.7f ? COLOR_BLACK
                        : _sacc_mps < GNSS_VSI_SACC_MAX_MPS        ? COLOR_ORANGE
                        : COLOR_RED, COLOR_WHITE);
  if (gnss_acc_unknown()) backscreen.print("sAcc: --      R_vel: --");
  else backscreen.printf("sAcc:%.3fm/s  R_vel:%.4fm2", _sacc_mps, _r_vel);
  y += line_height;

  bool _gnss3d2 = get_gnss_fixok() && get_gnss_fixtype() >= 3;
  const int   _nsv2   = get_gnss_numsat();
  const float _vacc2  = get_gnss_vacc_mm() / 1000.0f;
  // 入れる条件は imu.cpp の imu_gnss_vsi_gate() を読む（条件を書き写さない）。残差の門は観測ごとなのでここでは出さない（60 秒ログの innov=）
  const GnssVsiGate _g2 = imu_gnss_vsi_gate(_gnss3d2, _nsv2, _sacc_mps, _vacc2);
  bool _gate2    = (_g2 == GVSI_OK);
  backscreen.setCursor(2, y);
  if (gnss_acc_unknown()) {
    // ★ ミラー中は `loop()` が自機の KF へ GNSS を入れない（受信した機体の
    //   高度を入れると気圧基準と _gnss_kf_offset が壊れる。pons_link.md §5）。
    //   だから PASS/FAIL ではなく「入れていない」が正しい。
    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    backscreen.print("Gate: -- (no GNSS into KF)");
  } else if (_gate2) {
    backscreen.setTextColor(COLOR_GREEN, COLOR_WHITE);
    backscreen.printf("Gate:PASS sv%d sAcc%.2f vAcc%.1f", _nsv2, _sacc_mps, _vacc2);
  } else {
    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
    if (_g2 == GVSI_NO_3D)     backscreen.print("Gate:FAIL no 3D fix");
    else if (_g2 == GVSI_SATS) backscreen.printf("Gate:FAIL sats %d<%d", _nsv2, GNSS_VSI_MIN_SATS);
    else if (_g2 == GVSI_SACC) backscreen.printf("Gate:FAIL sAcc%.3f>=%.1f", _sacc_mps, GNSS_VSI_SACC_MAX_MPS);
    else                       backscreen.printf("Gate:FAIL vAcc%.1f>=%.0f", _vacc2, GNSS_VSI_VACC_MAX_M);
  }
  y += line_height;
#endif

  backscreen.setCursor(2, y);
  // ★ ミラー中は自機 KF に GNSS が入っていないので false。上の Gate と揃える。
  //   KF_GNSS_VEL_ENABLED = 0 のあいだは常に false（GNSS の速度を入れていない）。
  //   条件を満たして実際に入れているとき（imu_gnss_vsi_active()）だけ「+GNSS」と書く。
  bool _gnss3d_kf = (KF_GNSS_VEL_ENABLED != 0) && !link_mirror_active() && imu_gnss_vsi_active();
  if (get_imu_ok() && get_airdata_ok() && _gnss3d_kf) {
    backscreen.setTextColor(COLOR_GREEN, COLOR_WHITE);
    backscreen.print("KF: Active (Baro+IMU+GNSS)");
  } else if (get_imu_ok() && get_airdata_ok()) {
    backscreen.setTextColor(COLOR_GREEN, COLOR_WHITE);
    backscreen.print("KF: Active (Baro+IMU)");
  } else if (get_airdata_ok() && _gnss3d_kf) {
    backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    backscreen.print("KF: Active (Baro+GNSS)");
  } else if (get_airdata_ok()) {
    backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    backscreen.print("KF: Active (Baro only)");
  } else {
    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
    backscreen.print("KF: Inactive (no baro)");
  }
}

// ============================================================
// Vario 詳細画面を描画する（screen_mode == MODE_VARIODETAIL 時）。
// page % 2 == 0: センサー接続状況・VSI 全比較・MS5611 気圧データ・GNSS 垂直速度。
// page % 2 == 1: IMU データ・Kalman 設定・GNSS VSI 融合。
// ヘッダーは GNSS DETAIL 同様に 10px 上にずらして pushSprite(0,-10) で転送。
// VSI バーは GPS_TFT_map.ino のループ内で airdata_updated タイミングに更新される。
void draw_variodetail(int page) {
  // ---- ヘッダー: GNSS DETAIL と同様に 10px 上ずらし ----
  header_footer.fillScreen(COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）

  const char* page_titles[] = {
    "VARIO 1:STATUS+VSI",
    "VARIO 2:IMU+KALMAN"
  };
  header_footer.setCursor(1, 11);  // +10px（GNSS DETAIL と同じオフセット）
  header_footer.print(page_titles[page % 2]);
  header_footer.pushSprite(0, -10);  // 10px 上にずらして底辺を y=39 に合わせる

  // ---- バックスクリーン（AA_FONT_SMALL を使用）----
  backscreen.fillScreen(COLOR_WHITE);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);

  if (page % 2 == 0) draw_vario_page1();
  else               draw_vario_page2();

  backscreen.pushSprite(0, 40);

  // ---- フッター: ページ番号 ----
  header_footer.fillScreen(COLOR_WHITE);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.drawFastHLine(0, 0, SCREEN_WIDTH, COLOR_BLACK);
  header_footer.setTextColor(COLOR_GRAY, COLOR_WHITE);
  header_footer.setCursor(2, 5);
  header_footer.printf("Page %d/2  (short: next / long: back)", page % 2 + 1);
  header_footer.pushSprite(0, SCREEN_HEIGHT - 40);
}


// 仰角・方位がまだ分からない衛星（posKnown == false）をフッターに並べる。
// 星座図に描くと全部が同じ点に重なって読めないため（gnss.cpp の handle_navsat()）。
// 位置が分かった衛星は次の描き直しで星座図へ移り、ここから消える。
//   - 記号は星座図と同じ: 色＝星座、塗り＝信号あり、輪＝信号なし。番号は黒。
//   - 信号のある衛星を先に並べる。入りきらない分は最後に "+N"（灰色）でまとめる。
//   - 内蔵フォント（6×8px）で 2 行。y0 は 1 行目の上端（フッターの中の座標）。
// ★ 抜けるときにフォントを AA_FONT_SMALL へ戻す（次の描き直しのヘッダーが使う）。
static void draw_unplaced_sats(int y0) {
  const int ROWS   = 2;
  const int ROW_H  = 10;
  const int LEFT   = 2;
  const int RIGHT  = SCREEN_WIDTH - 2;
  const int GAP    = 5;
  const int PLUS_W = GAP + 6 * 3;   // 最終行の "+NN" の分（衛星は最大 64 なので 3 文字）

  int total = 0;
  for (int i = 0; i < MAX_SATELLITES; i++)
    if (satellites[i].PRN != 0 && !satellites[i].posKnown) total++;
  if (total == 0) return;

  header_footer.unloadFont();
  header_footer.setTextSize(1);
  int x = LEFT, row = 0, drawn = 0;
  bool full = false;
  for (int pass = 0; pass < 2 && !full; pass++) {      // 0: 信号あり / 1: 信号なし
    for (int i = 0; i < MAX_SATELLITES; i++) {
      const SatelliteData &s = satellites[i];
      if (s.PRN == 0 || s.posKnown) continue;
      if ((s.SNR > 0) != (pass == 0)) continue;

      const int digits = (s.PRN >= 100) ? 3 : (s.PRN >= 10) ? 2 : 1;
      const int w = 8 + 6 * digits;                   // 記号 7px + 1px + 番号
      // 入る行を探す。最終行では、まだ後ろが残るなら "+NN" の分も空けておく。
      for (;;) {
        const bool last_row = (row == ROWS - 1);
        const int  need = w + ((last_row && drawn + 1 < total) ? PLUS_W : 0);
        if (x + need <= RIGHT) break;
        if (last_row) { full = true; break; }
        row++;
        x = LEFT;
      }
      if (full) break;

      const int y = y0 + row * ROW_H;
      const uint16_t color = sat_color(s.satelliteType);
      if (s.SNR > 0) header_footer.fillCircle(x + 3, y + 3, 3, color);
      else           header_footer.drawCircle(x + 3, y + 3, 3, color);
      header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
      header_footer.setCursor(x + 8, y);
      header_footer.print(s.PRN);
      x += w + GAP;
      drawn++;
    }
  }
  if (drawn < total) {
    header_footer.setTextColor(COLOR_GRAY, COLOR_WHITE);
    header_footer.setCursor(x, y0 + row * ROW_H);
    header_footer.printf("+%d", total - drawn);
  }
  header_footer.loadFont(AA_FONT_SMALL);
}

// GNSS DETAIL 1: スカイプロット（全衛星の方位・仰角を円形に描く）。
//   - 衛星種別（GPS=シアン, GLONASS=緑, GALILEO=青, QZSS=赤, BeiDou=オレンジ）で色分け。
//   - SNR=0 の衛星は小さい丸（追跡中だが信号が弱い）。
//   - 仰角・方位がまだ分からない衛星は図に描かず、フッターに並べる（draw_unplaced_sats）。
//   - フッター 1 行目に UTC 時刻と衛星数・フィックス状態。
//     ★ 日付はここから外した（並べる場所を空けるため）。日付は GNSS DETAIL 3 にある。
// ★ 3 枚とも自分でヘッダ・本体・フッタを描く。共通なのは fillScreen() だけ。
static void draw_gnss_page1() {
  // ヘッダー（凡例）: y を +10 してから pushSprite(0,-10) で push
  // → ヘッダー底辺が screen y=39 になり backscreen(y=40) との重複10px が解消する
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 11);  // +10
  header_footer.println("GNSS DETAIL 1:CONSTELLATION");
  header_footer.setTextColor(sat_color(SATELLITE_TYPE_GPS),     COLOR_WHITE); header_footer.setCursor(0, 28); header_footer.print("GPS ");  // +10
  header_footer.setTextColor(sat_color(SATELLITE_TYPE_GLONASS), COLOR_WHITE); header_footer.print("GLO ");
  header_footer.setTextColor(sat_color(SATELLITE_TYPE_GALILEO), COLOR_WHITE); header_footer.print("GAL ");
  header_footer.setTextColor(sat_color(SATELLITE_TYPE_QZSS),    COLOR_WHITE); header_footer.print("QZS ");
  header_footer.setTextColor(sat_color(SATELLITE_TYPE_BEIDOU),  COLOR_WHITE); header_footer.print("BEI ");
  header_footer.setTextColor(sat_color(SATELLITE_TYPE_SBAS),    COLOR_WHITE); header_footer.print("SBS ");
  header_footer.pushSprite(0, -10);  // 10px 上にずらして底辺を y=39 に

  // フッター（見えるのは上の 40px）:
  //   y=2  : UTC 時刻（左）と 衛星数・フィックス（右寄せ）。AA_FONT_SMALL。
  //   y=20 / 30 : 位置の分からない衛星（draw_unplaced_sats）。
  // ★ AA_FONT_SMALL は 1 行 16px。日付まで入れると 1 行目が 270px になって収まらない。
  header_footer.fillSprite(COLOR_WHITE);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
  GnssTime time = get_gnss_time();
  header_footer.setCursor(2, 2);
  if (time.isValid())
    header_footer.printf("%02d:%02d:%02d UTC", time.hour(), time.minute(), time.second());
  else
    header_footer.print("--:--:-- UTC");
  char sats_str[24];
  // ★ ミラー中は**受信機自身**の衛星数と fix を出す（"RX:" を付ける）。このページのスカイプロットと時刻は
  //   受信機自身のもので、衛星数と fix だけミラーを通すと機体の値になり、出どころが混ざっていた
  //   （2026-11-10 まで）。機体の衛星数と fix は地図・GNSS DETAIL 3 に出ている。
  if (link_mirror_active()) {
    double la, lo, gs, tr;
    snprintf(sats_str, sizeof(sats_str), "RX:%d sats Fix=%s", get_gsa_numsat(),
             gnss_get_own_fix(la, lo, gs, tr) ? "yes" : "no");
  } else {
    snprintf(sats_str, sizeof(sats_str), "%d sats, Fix=%s", get_gnss_numsat(), get_gnss_fix() ? "yes" : "no");
  }
  header_footer.setCursor(SCREEN_WIDTH - 2 - header_footer.textWidth(sats_str), 2);
  header_footer.print(sats_str);
  draw_unplaced_sats(20);
  header_footer.pushSprite(0,SCREEN_HEIGHT-40);

  backscreen.fillSprite(COLOR_BLACK);                                              // 暗い背景
  backscreen.drawCircle(SKY_CX, SKY_CY, SKY_R, COLOR_GRAY);                        // 外周円（地平線 0°）
  backscreen.drawCircle(SKY_CX, SKY_CY, (int)lroundf(skyplot_r(30)), COLOR_BRIGHTGRAY);  // 仰角 30° リング
  backscreen.drawCircle(SKY_CX, SKY_CY, (int)lroundf(skyplot_r(60)), COLOR_BRIGHTGRAY);  // 仰角 60° リング

  // N/E/S/W ラベルを外周に描画（N は赤）
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_RED,   COLOR_BLACK); backscreen.setCursor(116, 4);   backscreen.print("N");
  backscreen.setTextColor(COLOR_WHITE, COLOR_BLACK); backscreen.setCursor(116, 228); backscreen.print("S");
  backscreen.setTextColor(COLOR_WHITE, COLOR_BLACK); backscreen.setCursor(228, 116); backscreen.print("E");
  backscreen.setTextColor(COLOR_WHITE, COLOR_BLACK); backscreen.setCursor(4,   116); backscreen.print("W");


  for (int i = 0; i < MAX_SATELLITES; i++) {
    if (satellites[i].PRN == 0) continue;  // Skip empty entries
    if (!satellites[i].posKnown) continue; // 位置が分からない衛星はフッターに並べてある
    //if(satellites[i].SNR == 0) continue; //Skip unknown signal strength.

    // Calculate position on display based on azimuth and elevation
    float azimuth = satellites[i].azimuth;
    float elevation = satellites[i].elevation;

    int x = skyplot_x(azimuth, elevation);
    int y = skyplot_y(azimuth, elevation);

    const uint16_t color = sat_color(satellites[i].satelliteType);

    // SNR あり: 塗り衛星+電波 (ICON_SAT)、SNR なし: 中抜き+電波なし (ICON_SAT_NOSIG)
    draw_mask(backscreen, x - ICON_SAT_W / 2, y - ICON_SAT_H / 2,
              ICON_SAT_W, ICON_SAT_H,
              (satellites[i].SNR > 0) ? ICON_SAT : ICON_SAT_NOSIG, color);

    char prnbuf[8];
    snprintf(prnbuf, sizeof(prnbuf), "%d", satellites[i].PRN);
    const int tw = backscreen.textWidth(prnbuf);
    int textx = x + ICON_SAT_W / 2 + 1;           // アイコン右端の 1px 右
    if (textx + tw > SCREEN_WIDTH) {
      textx = x - ICON_SAT_W / 2 - 1 - tw;        // 右端にはみ出すときはアイコンの左側へ
    }
    if (textx < 0) textx = 0;
    backscreen.setTextColor(COLOR_WHITE);         // 透過（背景でアイコンや円を消さない）
    backscreen.setCursor(textx, y - 3);
    backscreen.print(prnbuf);
  }
  backscreen.pushSprite(0,40);
}

// GNSS DETAIL 2: 最新 MAX_LAST_NMEA 件の UBX フレームラベル。
//   1 秒以内に受信したものは黒、古いものは灰色（鮮度の視覚化）。
// ※ ミラー中も含め、表示内容は受信機（親機）自身の GNSS 受信フレームで統一されている。
// 意図して直さない（2026-11-14 の監査）: 上を 50px のスプライトで消してから tft へ直接描くので 1Hz でちらつく（page3 も。地上の詳細画面だけ）
static void draw_gnss_page2() {
  tft.fillRect(0, 20, 240, 320-20, COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 1);
  header_footer.println("GNSS DETAIL 2: UBX frames");
  header_footer.pushSprite(0,0);

  tft.unloadFont();
  tft.setTextSize(1);
  int posy = 0;
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
  for (int i = 0; i < MAX_LAST_NMEA; i++) {
    posy += 18;
    tft.setCursor(1, posy);
    // 引き算して比べる（millis()-1000 は起動直後の 1 秒と millis の一周で回り込む）
    if((uint32_t)(millis() - get_gnss_nmea_time(i)) > 1000){
      tft.setTextColor(COLOR_GRAY);
    }else{
      tft.setTextColor(COLOR_BLACK);
    }
    tft.println(get_gnss_nmea(i));
  }
  tft.loadFont(AA_FONT_SMALL);  // Must load the font first
}

// GNSS DETAIL 3: GSA 情報（フィックス種別・DOP・緯度経度・使用衛星 PRN リスト）。
  // ---- page % 3 == 2: GSA 情報画面 ----------------------------------------
  // フィックス種別・DOP値・緯度経度・UTC時刻・測位使用衛星 PRN リストを表示する。
static void draw_gnss_page3() {
  tft.fillScreen(COLOR_WHITE);

  // ヘッダー
  header_footer.fillSprite(COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 1);
  header_footer.println("GNSS DETAIL 3: GSA INFO");
  header_footer.pushSprite(0, 0);

  tft.unloadFont();
  tft.setTextSize(1);
  int y = 22;

  // ★ ミラー中は出どころが混ざるページなので、1 行で断っておく。
  //   機体: 緯度経度・hAcc・fixOK・衛星数 ／ 自機: DOP・PRN・UTC・vAcc・sAcc。
  const bool _mirror = link_mirror_active();
  if (_mirror) {
    tft.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    tft.setCursor(1, y);
    tft.print("MIRROR: pos/hAcc=sender, rest=RX unit");
    y += 12;
  }

  // ---- Fix Status ----
  // ★ **fixtype はリンクに載っていない。** ミラー中に自機の fixtype を
  //   この大きさで出すと、**ボートの測位状態を機体のものとして読む**。
  //   運んでいる fixOK だけで決める（2D/3D の区別は付かない）。
  int fixtype = get_gnss_fixtype();
  const char* fixstr;
  uint16_t fixcolor;
  if (_mirror)           { const bool _ok = get_gnss_fixok();
                           fixstr = _ok ? "Fix" : "No Fix";
                           fixcolor = _ok ? COLOR_GREEN : COLOR_RED; }
  // ★ リプレイ中は fix の種類が CSV に無い（出ていたのは机の上の実機の状態。BUG-109）。gnssFixOK の無い 2D/3D は
  //   使えない fix なので No Fix と同じ扱い（位置を使う判定 ubx_pos_valid と同じ。BUG-100）
  else if (getReplayMode()) { fixstr = "Replay"; fixcolor = COLOR_GRAY; }
  else if (fixtype >= 2 && !get_gnss_fixok()) { fixstr = "No Fix"; fixcolor = COLOR_RED; }   // 文字数は 6 にそろえる（前の字が残る）
  else if (fixtype == 3) { fixstr = "3D Fix"; fixcolor = COLOR_GREEN; }
  else if (fixtype == 2) { fixstr = "2D Fix"; fixcolor = COLOR_ORANGE; }
  else                   { fixstr = "No Fix"; fixcolor = COLOR_RED; }

  tft.setTextSize(2);
  tft.setTextColor(fixcolor, COLOR_WHITE);
  tft.setCursor(1, y);
  tft.printf("Fix: %s", fixstr);
  y += 20;

  // ---- 衛星使用数 ----
  tft.setTextSize(1);
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
  tft.setCursor(1, y);
  tft.printf("Sats used: %d / total: %d", get_gsa_numsat(), get_gnss_numsat());
  y += 14;

  // 意図して直さない（2026-11-14 の監査）: リプレイ中の hAcc・DOP は机の上の実機の値のまま（CSV に無い。fix の表示だけ Replay にしてある）
  // ---- DOP ----
  // DOP 値: 1未満=非常に良好(緑), 2未満=良好(黒), 5未満=やや悪い(オレンジ), 5以上=悪い(赤)
  auto dopColor = [](float d) -> uint16_t {
    if (d < 1.0f) return COLOR_GREEN;
    if (d < 2.0f) return COLOR_BLACK;
    if (d < 5.0f) return COLOR_ORANGE;
    return COLOR_RED;
  };
  float pdop = get_gnss_pdop();
  float hdop = get_gnss_hdop();
  float vdop = get_gnss_vdop();

  tft.setCursor(1, y);
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("PDOP:");
  tft.setTextColor(dopColor(pdop), COLOR_WHITE);
  tft.printf("%.2f  ", pdop);
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("HDOP:");
  tft.setTextColor(dopColor(hdop), COLOR_WHITE);
  tft.printf("%.2f", hdop);
  y += 14;

  tft.setCursor(1, y);
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("VDOP:");
  tft.setTextColor(dopColor(vdop), COLOR_WHITE);
  tft.printf("%.2f", vdop);
  y += 18;

  // ---- 緯度・経度 ----
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
  tft.setCursor(1, y);
  tft.printf("Lat: %.6f", get_gnss_lat());
  y += 12;
  tft.setCursor(1, y);
  tft.printf("Lon: %.6f", get_gnss_lon());
  y += 18;

  // ---- UTC 時刻・日付 ----
  GnssDate date = get_gnss_date();
  GnssTime time = get_gnss_time();
  tft.setCursor(1, y);
  if (date.isValid() && time.isValid()) {
    tft.printf("UTC %04d-%02d-%02d  %02d:%02d:%02d",
      date.year(), date.month(), date.day(),
      time.hour(), time.minute(), time.second());
  } else {
    tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
    tft.print("UTC: --");
  }
  y += 18;

  // ---- GNSS ボーレート ----
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.setCursor(1, y);
  tft.printf("Baud: %lu bps", get_gnss_baudrate());
  y += 14;

  // ---- 測位使用衛星 PRN リスト ----
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.setCursor(1, y);
  tft.print("PRNs in fix:");
  y += 12;
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
  tft.setCursor(1, y);
  int col = 0;
  for (int i = 0; i < 12; i++) {
    int prn = get_gsa_prn(i);
    if (prn == 0) continue;
    if (col > 0) tft.print(" ");
    tft.printf("%3d", prn);
    col++;
    if (col == 8) { y += 12; tft.setCursor(1, y); col = 0; }
  }

  // ---- UBX NAV-PVT 精度情報 ----------------------------------------
  // gnssFixOK・hAcc・vAcc・sAcc を色分け表示する。
  // 閾値: hAcc <5m=緑 / <25m=橙 / ≥25m=赤、vAcc <10m=緑 / <50m=橙 / ≥50m=赤
  //        sAcc <0.3m/s=緑 / <3m/s=橙 / ≥3m/s=赤
  y += 16;
  tft.drawFastHLine(0, y - 4, SCREEN_WIDTH, COLOR_GRAY);  // 区切り線

  // gnssFixOK
  tft.setCursor(1, y);
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("gnssFixOK:");
  bool fixOK = get_gnss_fixok();
  tft.setTextColor(fixOK ? COLOR_GREEN : COLOR_RED, COLOR_WHITE);
  tft.print(fixOK ? "YES" : "NO");
  y += 12;

  // hAcc / vAcc を横並び表示
  uint32_t hacc_mm = get_gnss_hacc_mm();
  float hacc_m = hacc_mm / 1000.0f;
  float vacc_m = get_gnss_vacc_mm() / 1000.0f;
  uint16_t haccColor = (hacc_m < 5.0f)  ? COLOR_GREEN : (hacc_m < 25.0f) ? COLOR_ORANGE : COLOR_RED;
  uint16_t vaccColor = (vacc_m < 10.0f) ? COLOR_GREEN : (vacc_m < 50.0f) ? COLOR_ORANGE : COLOR_RED;

  tft.setCursor(1, y);
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("hAcc:");
  if (hacc_mm == 0xFFFFFFFFu) {
    tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
    tft.print("--  ");
  } else {
    tft.setTextColor(haccColor, COLOR_WHITE);
    tft.printf("%.1fm  ", hacc_m);
  }
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("vAcc:");
  // ★ hAcc はリンクで運んでいるが vAcc は運んでいない。ミラー中にここへ
  //   受信機自身の vAcc を出すと、隣の hAcc と同じ機体の値に見える
  //   （gnss_acc_unknown() のコメント参照）。
  if (gnss_acc_unknown()) { tft.setTextColor(COLOR_GRAY, COLOR_WHITE); tft.print("--"); }
  else { tft.setTextColor(vaccColor, COLOR_WHITE); tft.printf("%.1fm", vacc_m); }
  y += 12;

  // sAcc（速度精度）。ミラー中は機体の値（電波で 8 発に 1 回。0.5 m/s 以上は 0.25 刻み）。gnss_sacc_shown() を通す
  float sacc_mps = 0.0f;
  const char* sacc_note;
  const bool  sacc_ok = gnss_sacc_shown(sacc_mps, sacc_note);
  uint16_t saccColor = (sacc_mps < 0.3f) ? COLOR_GREEN : (sacc_mps < 3.0f) ? COLOR_ORANGE : COLOR_RED;
  tft.setCursor(1, y);
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("sAcc:");
  if (!sacc_ok) { tft.printf("-- %s", sacc_note); }
  else {
    char sbuf[32];
    snprintf(sbuf, sizeof(sbuf), "%.2fm/s (%.1fkm/h)", sacc_mps, sacc_mps * 3.6f);
    if (sacc_mps >= 0.3f) {
      const int vx = tft.getCursorX();
      tft.drawRect(vx - 2, y - 2, tft.textWidth(sbuf) + 3, 11, saccColor);
    }
    tft.setTextColor(saccColor, COLOR_WHITE);
    tft.print(sbuf);
  }
  y += 14;

  // ---- AssistNow Autonomous（GNSS が自分で予測した衛星軌道） ----
  // ON/NG は GNSS 自身の申告（NAV-AOPSTATUS）で決める。設定を送っただけでは ON と出さない。
  // data = 予測データを持つ衛星数、use = いま予測軌道を使っている衛星数、
  // calc = 予測を計算中（この間は GNSS の消費電流が増える）。
  // ミラー中もこの行は自機の GNSS の話（ページ先頭の "rest=RX unit" に含まれる）。
  tft.setCursor(1, y);
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("ANA:");
  const int ana = get_gnss_ana_state();
  if (!GNSS_USE_ANA)  { tft.print("OFF"); }
  else if (get_gnss_ana_off_cold()) { tft.print("OFF(cold)"); }   // BT1 が切れていた起動は切る（QZSS のため。gnss.cpp）
  else if (ana < 0)   { tft.print("--"); }
  else if (ana == 0)  { tft.setTextColor(COLOR_RED, COLOR_WHITE);   tft.print("NG"); }
  else                { tft.setTextColor(COLOR_GREEN, COLOR_WHITE); tft.print("ON"); }
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
  tft.printf("  data:%d  use:%d", get_gnss_ana_data_svs(), get_gnss_ana_orbit_svs());
  if (get_gnss_ana_busy()) {
    tft.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    tft.print("  calc");
  }

  // ---- 受信の状態（MON-RF と NAV-SAT。2026-11-14〜）----
  // log.txt の 1 分ごとの `grf` 行と同じ物差しを、ログを取り出さずに現場で見るためのもの（gnss_rf_now()）。
  //   jam  = いまの CW 妨害の指標（0..255）。50+ = 直近 60 秒で jam が 50 以上だった秒数（grf の jam50）。
  //          6 秒（1 割）以上で橙、18 秒（3 割）以上で赤（GNSS 干渉試験で、焼けた主基板 C は 18〜71%、健全な主基板 F は 1.6〜12%）。
  //   C/N0 = 受信の強さ。上位 4 の平均・全体の平均 [dB-Hz] と追尾している衛星の数（屋外で上位 30 前後・追尾 15〜20 なら良好）。
  // ミラー中もこの 2 行は自機の GNSS の話（ページ先頭の "rest=RX unit" に含まれる）。
  const GnssRfNow rf = gnss_rf_now();
  y += 14;
  tft.setCursor(1, y);
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("RF ");
  if (!rf.valid) {
    tft.print("--");
  } else {
    tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
    tft.printf("jam:%u ", (unsigned)rf.jam);
    tft.setTextColor(rf.jam50 >= 18 ? COLOR_RED : rf.jam50 >= 6 ? COLOR_ORANGE : COLOR_BLACK, COLOR_WHITE);
    tft.printf("50+:%u/%u", (unsigned)rf.jam50, (unsigned)rf.n);
    tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
    tft.printf(" noise:%u agc:%u", (unsigned)rf.noise, (unsigned)rf.agc);
  }
  y += 12;
  tft.setCursor(1, y);
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.print("C/N0 ");
  if (!rf.valid || rf.trk == 0) {
    tft.print("--");
  } else {
    tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
    tft.printf("top4:%.1f mean:%.1f trk:%u", rf.cno4, rf.cnoall, (unsigned)rf.trk);
  }
}

// GNSS 詳細画面（screen_mode == MODE_GNSSDETAIL）。中身は各ページ関数のコメント。
void draw_gnssdetail(int page) {
  header_footer.fillScreen(COLOR_WHITE);
  // ページ番号は画面の見出しに合わせる（page%3: 0→1 枚目 / 1→2 枚目 / 2→3 枚目）。
  switch (page % 3) {
    case 0:  draw_gnss_page1(); break;
    case 1:  draw_gnss_page2(); break;
    default: draw_gnss_page3(); break;
  }
}

// ============================================================
//  チャンネル調査の一覧（screen_mode == MODE_CHSCAN、link.cpp の link_chscan_*）
//    選べるチャンネル（CH0 / 3 / 6 / 9 / 12）の雑音と、解読できた PONS を並べる。
//    その下に、アッパーバンドの CH15 / 21 / 27 を区切って並べる（SF11 のときはアッパーでは使えないので灰色）。
//    帯域ごとに一番静かなものに best を付ける（大会当日にローワーが混んでいたら、アッパーと比べて選ぶ）。
//    判断は link.cpp（link_chscan_best*）にあり、ここは並べて色を付けるだけ。
//    ★ チャンネルはここでは変えない。3 台そろえる必要があるので、WIRELESS 画面の Ch で人が選ぶ。
// ============================================================
void draw_chscan() {
  header_footer.fillScreen(COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 11);
  header_footer.print("CH SCAN");
  header_footer.pushSprite(0, -10);

  backscreen.fillScreen(COLOR_WHITE);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextWrap(false);
  const int lh = 14;
  int y = 4;

  // ---- 状態 ----
  const LinkScanState st = link_chscan_state();
  backscreen.setCursor(2, y);
  if (st == LINK_SCAN_RUNNING) {
    backscreen.setTextColor(COLOR_BLUE, COLOR_WHITE);
    backscreen.printf(" Scanning  sweep %u/%u", (unsigned)link_chscan_sweep(), (unsigned)LINK_SCAN_SWEEPS);
    y += lh;
    // 調べている間は送信も受信も止まっている。送信機ならボートが無信号になる
    backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    backscreen.setCursor(2, y);
    const uint8_t m = link_get_mode();
    backscreen.print(m == LINK_MODE_TX ? " TX paused while scanning"
                   : m == LINK_MODE_RX ? " RX paused while scanning"
                                       : " Radio busy while scanning");
  } else if (st == LINK_SCAN_DONE) {
    backscreen.setTextColor(COLOR_GREEN, COLOR_WHITE);
    backscreen.printf(" DONE  (%u sweeps, SF%u)", (unsigned)link_chscan_sweep(),
                      e220_profile_to_sf(link_get_radio_profile()));
  } else {
    backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    backscreen.printf(" STOPPED  (sweep %u)", (unsigned)link_chscan_sweep());
  }
  y += lh + 4;

  // ---- 一覧 ----
  // 列: 今の CH の印・CH・周波数・雑音の中央値・最大値・メモ
  static const int cx[6] = { 2, 12, 34, 86, 126, 166 };
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(cx[1], y); backscreen.print("CH");
  backscreen.setCursor(cx[2], y); backscreen.print("MHz");
  backscreen.setCursor(cx[3], y); backscreen.print("med");
  backscreen.setCursor(cx[4], y); backscreen.print("max");
  backscreen.setCursor(cx[5], y); backscreen.print("note");
  y += lh;

  const int8_t  best    = link_chscan_best();
  const int8_t  best_lo = link_chscan_best_band(false);
  const int8_t  best_up = link_chscan_best_band(true);
  const uint8_t cur     = link_get_radio_ch();
  for (uint8_t i = 0; i < LINK_SCAN_CH_COUNT; i++) {
    LinkScanRow r;
    link_chscan_row(i, &r);
    // ローワーとアッパーの境目に区切りの行（SF11 ならアッパーは使えないと書く）
    if (i == LINK_SCAN_LOWER_COUNT) {
      backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
      backscreen.setCursor(cx[1], y);
      backscreen.print(r.usable ? "-- upper band --" : "-- upper band (no SF11) --");
      y += lh;
    }
    // 今使っている CH には印。測っている CH は青。いまの SF で使えない CH は灰色。
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    if (r.ch == cur) { backscreen.setCursor(cx[0], y); backscreen.print(">"); }
    backscreen.setTextColor(r.measuring ? COLOR_BLUE : (r.usable ? COLOR_BLACK : COLOR_GRAY), COLOR_WHITE);
    backscreen.setCursor(cx[1], y); backscreen.printf("%u", r.ch);
    backscreen.setCursor(cx[2], y); backscreen.printf("%.1f", 920.8f + 0.2f * r.ch);
    if (r.n == 0) {
      backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
      backscreen.setCursor(cx[3], y);
      backscreen.print(r.measuring ? "..." : "--");
      y += lh;
      continue;
    }
    // 中央値は送信前チェックと同じしきい値（LINK_PF_NOISE_WARN_DBM）を超えたら橙
    backscreen.setTextColor(r.med > LINK_PF_NOISE_WARN_DBM ? COLOR_ORANGE : COLOR_BLACK, COLOR_WHITE);
    backscreen.setCursor(cx[3], y); backscreen.printf("%d", r.med);
    backscreen.setTextColor(r.burst ? COLOR_ORANGE : COLOR_BLACK, COLOR_WHITE);
    backscreen.setCursor(cx[4], y); backscreen.printf("%d", r.max);
    // メモ: 他チームの PONS（赤）> 自チームの送信機（灰）> 断続的な電波（橙）> 帯域で一番静か（緑）
    backscreen.setCursor(cx[5], y);
    if (r.pons_other > 0) {
      backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
      backscreen.print("PONS");
    } else if (r.pons_same > 0) {
      backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
      backscreen.print("own TX");
    } else if (r.burst) {
      backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
      backscreen.print("busy");
    } else if ((int8_t)i == best_lo || (int8_t)i == best_up) {
      backscreen.setTextColor(COLOR_GREEN, COLOR_WHITE);
      backscreen.print("best");
    }
    y += lh;
  }
  y += 4;

  // ---- まとめ ----
  backscreen.setCursor(2, y);
  if (best >= 0) {
    LinkScanRow b;
    link_chscan_row((uint8_t)best, &b);
    backscreen.setTextColor(COLOR_GREEN, COLOR_WHITE);
    backscreen.printf(" Quietest: CH%u (%d dBm)%s", b.ch, b.med, b.upper ? " UP" : "");
  } else {
    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    backscreen.print(" Quietest: --");
  }
  y += lh;
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.print(" Set Ch on WIRELESS (all 3)");
  y += lh + 4;
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.print(st == LINK_SCAN_RUNNING ? " short: stop   long: back"
                                           : " short: rescan  long: back");

  backscreen.unloadFont();
  // draw_wireless() と同じく自前で置く（push_backscreen は地図専用）。下部 40px 帯に UP 帯域の注意を出す。
  backscreen.pushSprite(0, 40);
  header_footer.fillScreen(COLOR_WHITE);
  header_footer.drawFastHLine(4, 1, SCREEN_WIDTH - 8, COLOR_GRAY);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextWrap(false);
  header_footer.setCursor(6, 5);
  header_footer.setTextColor(COLOR_ORANGE, COLOR_WHITE);
  header_footer.print("UP band: ");
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
  header_footer.print("10x pause, ");
  header_footer.setTextColor(COLOR_ORANGE, COLOR_WHITE);
  header_footer.print("no SF11");
  header_footer.setCursor(6, 21);
  header_footer.setTextColor(COLOR_ORANGE, COLOR_WHITE);
  header_footer.print("slower TX");
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
  header_footer.print(" (1.2-3.5s at SF8-10)");
  header_footer.unloadFont();
  header_footer.pushSprite(0, SCREEN_HEIGHT - 40);
}
