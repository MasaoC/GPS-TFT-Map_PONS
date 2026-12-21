// ============================================================
// File    : display_tft.cpp
// Project : PONS v7 (Pilot Oriented Navigation System for HPA)
// Role    : TFT 描画の実装。ポリゴン地図（内蔵/SD）、コンパス、飛行コース矢印、
//           ヘッダー/フッター、通知ボックス、無線のオーバーレイ、設定画面、
//           SDDetail/マップリスト/リプレイ選択画面。
//           地図背景そのものは vectormap.cpp が描く。
//           描画の共通部品として、多角形の塗りつぶし（スキャンラインeven-odd）と
//           線分の画面クリップ・非アンチエイリアス太線もここに置く。
//           ★ スプライト（tft/backscreen/header_footer/vsi_sprite）とフォント定義は
//             ここが持つ。VARIO / GNSS DETAIL の詳細画面は 0.990 で
//             display_pages.cpp へ分けた（あちらは借りて描く）。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/12/10
// ============================================================
// Updates TFT display using TFT-eSPI library.

#include <cstring>  // for strlen and strcpy
#include <string>
#include <cstdlib>  // for malloc and free

#include "settings.h"
#include "display_tft.h"
#include "attitude.h"
#include "ias.h"         // ヘッダー右の大きい枠に何を出すか（平均ピッチ / 推定 IAS* / 真方位）
#include "link.h"
#include "lora_link/link_wire2.h"  // WIRELESS LINK に出す自機の RF 形式
#include "live.h"     // ライブ配信の LIVE の印（受信機の地図。draw_link_icons）
#include "power.h"    // USB 判定・電源経路の異常・SW OFF のまま充電（電池表示と地図の注意）
#include "src/readiness.h"  // 本番前チェック（設定画面の右上）
#include "e220.h"     // 無線設定画面で SF と周波数を出すため
#include "src/flashdata/link_icons.h"
#include "src/flashdata/logo_data.h"
#include "gnss.h"
#include "mysd.h"
#include "src/navdata.h"
#include "src/flashdata/font_data.h"
#include "src/sound.h"
#include "src/button.h"
#include "airdata.h"
#include "imu.h"
#include "src/imu_sensor.h"   // imu_sensor_name()
#include "backlight.h"    // 照度センサー（VEML7700）の状態と照度（起動画面・設定画面のフッター）
#include "src/vectormap.h"
#include "TFT_eSPI/CopySetupFile_TFT_eSPI.h"


// ---- 処理時間計測変数（IMU の読み出しを飢えさせない調査用、デバッグビルドのみ） ----
#ifndef RELEASE
TimingStat ts_draw_header     = TSTAT_INIT("C0_draw_header");
TimingStat ts_push_backscreen = TSTAT_INIT("C0_push_backscreen");
#endif

// ===== TFT スプライト =====
// tft        : TFT_eSPI 本体（240×320px）。直接描画は非推奨で、スプライト経由が基本。
// backscreen : メインの 240×240 マップ描画用スプライト。描画後 pushSprite(0,50) で転送。
// header_footer: ヘッダー（50px）・フッター（30px）共有スプライト。pushSprite で位置を変えて転送。
TFT_eSPI tft = TFT_eSPI();                 // Invoke custom library
volatile bool tft_pio_ready = false;       // tft.begin() が PIO を確保し終えた（display_tft.h）
TFT_eSprite backscreen = TFT_eSprite(&tft);
TFT_eSprite header_footer = TFT_eSprite(&tft);
TFT_eSprite vsi_sprite = TFT_eSprite(&tft);  // VSIインジケーター (5×240px, 16bit, 2,400 Byte)

int draw_average_pitch_label(int x, int y, uint16_t color) {
  backscreen.setTextColor(color);
  const int width = backscreen.drawString("P", x, y + 2);
  backscreen.fillRect(x + 1, y, width - 1, 2, color);
  return width;
}

void draw_average_alpha_label(int x, int y, uint16_t color) {
  // AA_FONT_SMALL の小文字と同じ高さの α。平均バーと字形だけを描く。
  static const uint8_t alpha[] PROGMEM = {
    0x38, 0x00, // ..###.....
    0x6C, 0xC0, // .##.##..##
    0xC6, 0x80, // ##...##.#.
    0xC3, 0x80, // ##....###.
    0xC3, 0x00, // ##....##..
    0xC7, 0x00, // ##...###..
    0x6D, 0x80, // .##.##.##.
    0x38, 0xC0, // ..###...##
  };
  backscreen.fillRect(x + 1, y + 1, 10, 2, color);
  backscreen.drawBitmap(x + 1, y + 4, alpha, 10, 8, color);
}

// 詳細画面の見出しのフォント（理由は display_tft.h）
void header_font_detail() {
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextSize(1);
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// 1 秒ごとに反転する点滅の位相。**周期をここ 1 か所に持つ**（画面のあちこちで
// 同じ点滅を手書きしていたので、速さを変えたいときに揃わなくなる）。
// ★ 地図の再描画は最長 1050ms 間隔なので、これより速い点滅は**サンプルが追いつかず
//   止まって見える**（settings.h の LINK_FRAME_BLINK_MS に同じ注意書きがある）。
static inline bool blink_1s() { return (millis() / 1000) % 2 == 0; }

// ===== 地図方向モード =====
// NORTHUP: 地図は常に北が上。TRACKUP: 進行方向が上に来るように回転する。
#define MODE_TRACKUP 0
#define MODE_NORTHUP 1
#define MODE_SIZE 2
// ★ 初期値は **SD を読めなかったときの既定値**（SD があれば loadSettings() が上書きする）。
int upward_mode = MODE_TRACKUP;




extern volatile int sound_volume;
extern volatile bool vario_inhibit;
extern int screen_mode;
extern int destination_mode;


// 地図座標から作った線を backscreen に描く際は、必ずこの 2 つを使うこと。
// 緯度経度由来の座標は高倍率で画面外へ大きく飛び出し、そのまま TFT_eSPI に
// 渡すと画面外を延々と走査して 1 フレームに数百 ms かかる
// （理由は clip_line_to_screen のコメント）。
static inline void draw_clipped_line(int x0, int y0, int x1, int y1, uint16_t col) {
  if (!clip_line_to_screen(&x0, &y0, &x1, &y1)) return;
  backscreen.drawLine(x0, y0, x1, y1, col);
}
static inline void draw_clipped_wideline(int x0, int y0, int x1, int y1, int w, uint16_t col) {
  if (!clip_line_to_screen(&x0, &y0, &x1, &y1)) return;
  backscreen.drawWideLine(x0, y0, x1, y1, w, col);
}

// 地図座標から作った線を、本数が多い箇所で描くための関数。
//
// TFT_eSPI の drawWideLine は bg_color の既定値が 0x00FFFFFF で、この経路では
// アンチエイリアス画素ごとに readPixel() を呼んで setWindow をやり直し、さらに
// wedgeLineDistance() の浮動小数点距離計算を画素ごとに行う（drawWedgeLine 参照）。
// 見た目は綺麗だが単価が高く、地図の道路や 500 点のトラックのように線が数百〜数千本
// になる描画では支配的なコストになる。
// 240px の画面ではアンチエイリアスの効果も小さいので、平行な drawLine を重ねて太らせる。
//
// 誘導線やパイロン基準線のように本数が少なく目立つ線は、従来どおり
// draw_clipped_wideline（アンチエイリアス付き）のままにしてある。
void draw_map_line(int x0, int y0, int x1, int y1, int w, uint16_t col) {
  if (!clip_line_to_screen(&x0, &y0, &x1, &y1)) return;
  backscreen.drawLine(x0, y0, x1, y1, col);
  if (w <= 1) return;
  // 線の主方向に対して垂直側へずらして重ねる（斜めでも太さがほぼ揃う）
  const bool steep = abs(y1 - y0) > abs(x1 - x0);
  for (int o = 1; o <= (w - 1) / 2; o++) {
    if (steep) {
      backscreen.drawLine(x0 - o, y0, x1 - o, y1, col);
      backscreen.drawLine(x0 + o, y0, x1 + o, y1, col);
    } else {
      backscreen.drawLine(x0, y0 - o, x1, y1 - o, col);
      backscreen.drawLine(x0, y0 + o, x1, y1 + o, col);
    }
  }
  if (w % 2 == 0) {  // 偶数幅は片側にもう 1 本足す
    if (steep) backscreen.drawLine(x0 + w / 2, y0, x1 + w / 2, y1, col);
    else backscreen.drawLine(x0, y0 + w / 2, x1, y1 + w / 2, col);
  }
}

// 地図方向モードを NORTHUP ↔ TRACKUP で切り替える。
void toggle_mode() {
  upward_mode = (upward_mode + 1) % MODE_SIZE;
}

bool is_northupmode() { return upward_mode == MODE_NORTHUP; }
bool is_trackupmode() { return upward_mode == MODE_TRACKUP; }

// TRACKUP モードでは自機を画面下寄り（BACKSCREEN_SIZE*3/4）に表示し、前方視界を広げる。
// NORTHUP モードでは従来通り中央（BACKSCREEN_SIZE/2）を返す。
inline int get_self_cy() {
  return is_trackupmode() ? (BACKSCREEN_SIZE * 3 / 4) : (BACKSCREEN_SIZE / 2);
}



// 緯度経度をスプライト（backscreen）上のピクセル座標に変換する。
// Mercator 投影で X（経度差）・Y（緯度差）を km 距離に変換し、
// mapScale（px/km）を掛けてピクセル量にする。
// mapUpDirection（度）だけ回転させることで TRACKUP モードに対応する。
// スプライト中心が現在位置（mapCenterLat/Lon）に対応する。
// 戻り値の Y 座標は TFT 座標系（下が正）のため yDist を反転させる。
cord_tft latLonToXY(float lat, float lon, float mapCenterLat, float mapCenterLon, float mapScale, float mapUpDirection) {
  // Calculate x distance (longitude) = Approx distance per degree longitude in km with Mercator projection.
  float xDist = (lon - mapCenterLon) * 111.321;  // 1 degree longitude = ~111.321 km
  // Calculate y-coordinates in Mercator projection
  // ★ 地図中心の Mercator Y は 1 フレームの間ずっと同じ値なのに、以前は呼ばれるたびに
  //   log(tan()) を計算し直していた。航跡 500 点を描くだけで無駄が 500 回分になる。
  //   入力が変わったときだけ計算する（pla_centerline_bearing_rad() と同じやり方）。
  //   latLonToXY() は Core0 の描画からしか呼ばれないので static で問題ない。
  static float  cached_center_lat = NAN;
  static double cached_yA         = 0;
  if (mapCenterLat != cached_center_lat) {
    // 値を先に書き、**キーは最後に公開する**（init_destinations() と同じ流儀）。
    // 逆順だと「キーは新しいのに値がまだ古い」状態が一瞬できる。
    // いまは同時に読む主体がいないので実害は無いが、順序を揃えておく。
    cached_yA         = latitudeToMercatorY(mapCenterLat);
    cached_center_lat = mapCenterLat;
  }
  double yA = cached_yA;
  double yB = latitudeToMercatorY(lat);
  // Calculate the distance on the y-axis
  double yDist = (yB - yA)* 6378.22347118;// 1 radian latitude（Mercator Y軸）= 111.321 *180/3.1415 = 6378.22347118 km（地球半径に相当）
  // Apply scale factor
  xDist *= mapScale;
  yDist *= mapScale;
  // Apply rotation for map up direction
  float angleRad = mapUpDirection * DEG_TO_RAD;
  float rotatedX = xDist * cos(angleRad) - yDist * sin(angleRad);
  float rotatedY = xDist * sin(angleRad) + yDist * cos(angleRad);
  // Translate to screen coordinates
  // TRACKUP: 自機は get_self_cy()=180 を基準、NORTHUP: 120（中央）
  return cord_tft{
    (BACKSCREEN_SIZE / 2) + (int)rotatedX,
    get_self_cy() - (int)rotatedY  // Y is inverted on the screen
  };
}





// TFT ディスプレイと描画スプライトを初期化する。
// 1. TFT_WR / TFT_DC を LOW にしてから TFT を起動する。
// 2. VERTICAL_FLIP マクロでパネル向きを切り替える（setRotation）。
// 3. backscreen（240×BACKSCREEN_SIZE）と header_footer（240×HEADERFOOTER_HEIGHT）スプライトを作成する。
// スプライトは一度だけ作成すれば再利用できるため、created() で二重作成を防ぐ。
void setup_tft() {

  //TFT_WR 
  gpio_init(TFT_WR);
  gpio_set_dir(TFT_WR, GPIO_OUT);
  gpio_put(TFT_WR, 0);


  //TFT_DC
  gpio_init(TFT_DC);
  gpio_set_dir(TFT_DC, GPIO_OUT);
  gpio_put(TFT_DC, 0);


  tft.begin();
  // Core1 の setup1() はこれを待ってから SD.begin() する（PIO の取り合いを避ける。display_tft.h）。
  tft_pio_ready = true;

#ifdef VERTICAL_FLIP
  tft.setRotation(0);           //set 0 for newhaven
#else
  tft.setRotation(2);           //set 2 for normal（VERTICAL_FLIP 未定義時）
#endif

  tft.loadFont(AA_FONT_SMALL);  // Must load the font first
  tft.fillScreen(COLOR_WHITE);



  if(!backscreen.created()){
    backscreen.setColorDepth(16);
    backscreen.createSprite(SCREEN_WIDTH, BACKSCREEN_SIZE);
    backscreen.loadFont(AA_FONT_SMALL);
  }
  if(!header_footer.created()){
    header_footer.setColorDepth(16);
    header_footer.createSprite(SCREEN_WIDTH, HEADERFOOTER_HEIGHT);
    header_footer.loadFont(NM_FONT_LARGE);
  }
  // VSIスプライト: 5px幅 × 240px高さ、16bit色深度（RAM消費 2,400 Byte）
  if(!vsi_sprite.created()){
    vsi_sprite.setColorDepth(16);
    vsi_sprite.createSprite(VSI_W, BACKSCREEN_SIZE);
  }
}



// ※ かつてここに Point / Text / TextManager（ID 付きテキストの差分更新描画）があったが、
//    最終的な利用箇所が設定画面のタイトル 1 箇所だけになったため v0.947 で削除した。
//    画面外判定は cord_tft::isOutsideTft()（display_tft.h）を使うこと。





// 指定した km 値のスケールバーを backscreen の右下端に描画する。
// 右上の無線アイコン列（y=51〜103）と重ならないサイズ（125px 以内）のときのみ描画し、true を返す。
// 緯度補正（cos(lat)）を加えることで Mercator 歪みに対応したスケールを表示する。
bool try_draw_km_distance(float scale, float km) {
  double latnow = get_gnss_lat();
  if(latnow <-80 || latnow > 80){
    latnow = 35;
  }
  int distance_px =  scale*km/cos(radians(latnow));//scale * km;  //scale is px/km
  if(distance_px > 125)
    return false;

  int ypos = 240-2;
  int xpos = 240-2-5;  // VSI（右端5px）と重ならないよう5px左にオフセット

  backscreen.drawFastVLine(xpos, ypos-distance_px, distance_px, COLOR_BLACK);
  backscreen.drawFastHLine(xpos-5, ypos, 5, COLOR_BLACK);
  backscreen.drawFastHLine(xpos-5, ypos-distance_px, 5, COLOR_BLACK);
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_BLACK);
  if(km >= 100){
    backscreen.setCursor(xpos-18,ypos-distance_px-8);
    backscreen.printf("%d",(int)km);
  }
  else if(km < 1.0 ){
    backscreen.setCursor(xpos-18,ypos-distance_px-8);
    backscreen.printf("%.1f",km);
  }else{
    backscreen.setCursor(xpos-11,ypos-distance_px-8);
    backscreen.printf("%d",(int)km);
  }
  backscreen.setCursor(xpos-12,ypos-distance_px);
  backscreen.print("km");
  return true;
}


// コンパスの N/E/S/W ラベルを backscreen 上に描画する。
// truetrack: 現在の真方位（度）。N/E/S/W の位置は truetrack 方向を基準に算出する。
// NORTHUP モードでは dist=100px（広め）、TRACKUP モードでは dist=73px（狭め）にして
// 進行方向矢印（draw_triangle）と重ならないようにする。
// N/E/S/W は真方位。磁気コンパスを載せない方針になったので偏角補正はしない。
void draw_compass(float truetrack, uint16_t col) {
  backscreen.setTextWrap(false);
  // 半径は元の 2/3。地図左下のピッチ・ロール表示と N/E/S/W が重なって
  // 読みにくかったため縮めてある（針の長さ get_needle_len() は変えていない）。
  int dist = 73 * 2 / 3 - 4;
  if (is_northupmode()) {
    dist = 100 * 2 / 3 - 4;
  }
  int centerx = BACKSCREEN_SIZE / 2;
  int centery = get_self_cy();  // TRACKUP=180, NORTHUP=120
  // 偏角は加えない（真方位表示）
  float radian = deg2rad(truetrack);
  backscreen.setTextColor(col, COLOR_WHITE);
  backscreen.setTextSize(2);
  backscreen.loadFont(AA_FONT_SMALL);
  

  cord_tft n = { int(centerx + sin(-radian) * dist), int(centery - cos(radian) * dist) };
  cord_tft e = { int(centerx + cos(radian) * dist), int(centery - sin(radian) * dist) };
  cord_tft s = { int(centerx + sin(radian) * dist), int(centery + cos(radian) * dist) };
  cord_tft w = { int(centerx - cos(-radian) * dist), int(centery - sin(-radian) * dist) };
  if (!n.isOutsideTft()) {
    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);  // N は赤
    backscreen.setCursor(n.x - 5, n.y - 5);
    backscreen.print("N");
    backscreen.setTextColor(col, COLOR_WHITE);         // 残りは元の色に戻す
  }
  if (!e.isOutsideTft()) {
    backscreen.setCursor(e.x - 5, e.y - 5);
    backscreen.print("E");
  }
  if (!s.isOutsideTft()) {
    backscreen.setCursor(s.x - 5, s.y - 5);
    backscreen.print("S");
  }
  if (!w.isOutsideTft()) {
    backscreen.setCursor(w.x - 5, w.y - 5);
    backscreen.print("W");
  }

  // 斜め方位（NW/NE/SE/SW）は画面が混むので描かない。
  backscreen.setTextWrap(true);
}




// 現在のスケールに適した距離スケールバーを最大 2 本描画する。
// 候補リストを大きい順に試し、140px 以内に収まる最初の 2 候補を表示する。
// 2 本描画したら終了（それ以上は画面が煩雑になるため）。
void draw_km_distances(float scale) {
  const float distances[] = {400, 200, 100, 50, 20, 10, 5, 2, 1, 0.4, 0.2};
  int draw_counter = 0;

  backscreen.unloadFont();

  for (float d : distances) {
    if (try_draw_km_distance(scale, d)) {
      draw_counter++;
      if (draw_counter >= 2)
        break;
    }
  }

  // スケールバーが 2 本に届かなくても必ずフォントを戻す。
  // 戻し忘れると以降に描く [GS]/[m/s]/[MT] やコース警告が内蔵フォントになり、
  // 表示が崩れる（スケールによって発生したりしなかったりする不具合の原因）。
  backscreen.loadFont(AA_FONT_SMALL);
}

// ===== マップ描画管理変数 =====
bool fresh = false;         // 地図の強制再描画フラグ（スケール変更時などに true にする）
float last_scale = 1.0;     // 前回描画時のスケール（変化を検知するための記憶値）
float last_up = 0;          // 前回描画時の mapUpDirection







#define TRIANGLE_HWIDTH 6
#define TRIANGLE_SIZE 18





extern float last_tone_tt;
extern unsigned long trackwarning_until;



// ---- 地図に重ねる通知の箱が、いまのフレームで使っている縦の範囲 ----
// ★ 箱は 1 フレームのうちに描く順番が決まっている（地図の上のコース警告 → push_backscreen() の通知 →
//   最後に GNSS の状態の箱）。最後の GNSS の状態の箱（Scanning / Weak GNSS Signal）だけは、
//   **空いている段を探して置く**（draw_nomapdata）。同時に出うる通知が多く、決まった段では
//   どこかと必ず重なるため（2026-11-08。NORTHUP の 145.. は無信号・送信前チェック 148..、
//   TRACKUP の 192.. は SW OFF・高温・電源の異常 190.. と重なっていた）。
// ★ 点滅で消えている相のあいだも範囲は押さえる（notice_reserve を点滅の判定より先に呼ぶ）。
//   押さえないと、GNSS の状態の箱が 1 秒ごとに段を行き来する。
// ★ 一覧は push_backscreen() の最後（TFT へ送った直後）に空にする。
// 地図に通知の箱が出ていたかは map_notice_shown() で読める（自動減光が見る。backlight.cpp）。
#define NOTICE_RES_MAX 10
static int16_t  s_res_y0[NOTICE_RES_MAX], s_res_y1[NOTICE_RES_MAX];
static uint8_t  s_res_n          = 0;
static uint8_t  s_notice_last_n  = 0;   // 最後に送った地図に出ていた箱の数（減光を止める箱だけ）
// 減光を止めない箱の数（このフレーム）。NOT READY の箱（draw_readiness_notice）だけ（2026-12-01、ユーザー）。
static uint8_t  s_res_quiet_n    = 0;
static uint32_t s_notice_last_ms = 0;   // その地図を送った時刻

static void notice_reserve(int y, int h) {
  if (s_res_n >= NOTICE_RES_MAX) return;
  s_res_y0[s_res_n] = (int16_t)y;
  s_res_y1[s_res_n] = (int16_t)(y + h);
  s_res_n++;
}

static bool notice_free(int y, int h) {
  for (uint8_t i = 0; i < s_res_n; i++)
    if (y < s_res_y1[i] && y + h > s_res_y0[i]) return false;
  return true;
}

// 地図に通知の箱（警告・注意・充電ポップアップ・GNSS の状態）が出ているか。
// ★ 地図を描いていない画面では古くなるので false にする（地図は 2Hz か 1050ms ごとに描き直す）。
bool map_notice_shown() {
  if (s_notice_last_n == 0) return false;
  return millis() - s_notice_last_ms < 2UL * SCREEN_FRESH_INTERVAL + 500UL;
}

// コース逸脱警告ボックスを backscreen に描画する。
// 1 秒おきに点滅（blink_1s）し、
// steer_angle の符号で "Turn RIGHT" / "Turn LEFT" を切り替える。
// 呼び出しはメインの draw ループから angle_diff > 15° のときに行われる。
// ★ 段の予約（notice_reserve）はここで、描くのは push_backscreen() の draw_course_warning_box()。
//   旋回指示の赤い弧と三角（draw_steer_overlay）を無線アイコンより上へ移したので、ここで描くと
//   その弧と三角が「Turn LEFT!」の文字の上に重なる（NORTHUP の半径 88〜108px の円は y=175..200 の箱を横切る）。
//   警告の箱は弧より上に置く（2026-11-19）。ESKF の行より上なのは前と同じ。
static bool  s_cw_pending = false;
static float s_cw_angle   = 0.0f;
void draw_course_warning(float steer_angle){
  // 点滅で消えている相も押さえる（GNSS の状態の箱がこの段を避けるように。notice_reserve の ★）
  notice_reserve(is_trackupmode() ? (get_self_cy() + 12) : 175, 25);
  s_cw_pending = true;
  s_cw_angle   = steer_angle;
}

static void draw_course_warning_box(){
  if (!s_cw_pending) return;
  s_cw_pending = false;   // 次のフレームは draw_course_warning() が決め直す
  const float steer_angle = s_cw_angle;
  if(blink_1s()){
    // TRACKUP: 自機アイコン尾翼（cy+9=189）の下にボックスを配置する
    int box_y = is_trackupmode() ? (get_self_cy() + 12) : 175;  // TRACKUP=192, NORTHUP=175
    backscreen.fillRect(5, box_y, SCREEN_WIDTH-5*2, 25, COLOR_WHITE);
    backscreen.drawRect(5, box_y, SCREEN_WIDTH-5*2, 25, COLOR_RED);
    backscreen.drawRect(6, box_y+1, SCREEN_WIDTH-5*2-2, 25-2, COLOR_RED);
    backscreen.setTextColor(COLOR_RED);
    if(steer_angle > 0){
      backscreen.setCursor(23, box_y+5);
      backscreen.print("Turn RIGHT! Turn RIGHT!");
    }
    else{
      backscreen.setCursor(30, box_y+5);
      backscreen.print("Turn LEFT! Turn LEFT!");
    }
    // 地図用の文字色に戻して抜ける（直後の draw_gs_track() へ赤色が漏れないようにする）
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  }
}

extern float course_warning_index;
const int NEEDLE_LEN_NORTHUP = 120;  // 針の長さ（px）。スプライト半径の最大値に合わせてある。
const int NEEDLE_LEN_TRACKUP = 180;  // TRACKUP モード用: 自機が下寄りのため前方スペースが広く、長めにする。
const int NEEDLE_LEN = NEEDLE_LEN_NORTHUP;  // 後方互換用。実際の使用箇所では get_needle_len() を推奨。
inline int get_needle_len() { return is_trackupmode() ? NEEDLE_LEN_TRACKUP : NEEDLE_LEN_NORTHUP; }

// 機体位置マーカー（飛行機アイコン）とコース逸脱表示を backscreen に描画する。
//
// NORTHUP モード（自機マーカー + コース針）:
//   - 機体アイコン: 主翼の横棒、尾翼の横棒、胴体線の 3 本で表現（進行方向 = ttrack）。
//   - True Track 維持針(三角形): 長さ NEEDLE_LEN の太線（last_tone_tt 方向へ伸びる）。
//   - コース逸脱 arc: steer_angle に比例した赤い弧で偏差を視覚化。
//   - 誘導三角形: steer_angle > 15°, 55°, 100° の 3 段階で赤い三角形を追加表示。
//     ※ trackwarning_until で警告持続時間を管理し、時間切れ後は黒枠のみに戻る。
//
// TRACKUP モード（固定マーカー）:
//   - 進行方向は常に上なので、中心の垂直線 + 翼横棒の固定アイコンのみ描画する。

// GNSS fix なし時に飛行機マークの代わりにグレーの × を中央に描画する。
// × のサイズは飛行機アイコンと同程度（腕の長さ 12px）。
void draw_nofix_cross() {
  const int cx   = BACKSCREEN_SIZE / 2;  // = 120（X は常に中央）
  const int cy   = get_self_cy();        // TRACKUP=180, NORTHUP=120
  const int arm  = 12;                   // × の腕の長さ [px]
  // TRACKUP: GNSS 精度に関わらず、進行方向を示す縦線は常に表示する
  if (is_trackupmode()) {
    const int shortening = 15;
    backscreen.drawFastVLine(cx,     shortening, cy - shortening - 5, COLOR_BLACK);
    backscreen.drawFastVLine(cx + 1, shortening, cy - shortening - 5, COLOR_BLACK);
  }
  backscreen.drawWideLine(cx - arm, cy - arm, cx + arm, cy + arm, 3, COLOR_GRAY);
  backscreen.drawWideLine(cx + arm, cy - arm, cx - arm, cy + arm, 3, COLOR_GRAY);
}

// hAcc 不良時に飛行機マークの代わりに自機位置の不確かさ円を描画する。
// gnssFixOK=false の場合は常にこの関数が呼ばれる。
// 動作:
//   1. 中心に青い塗りつぶし小円（HDOP_CENTER_DOT_RADIUS px）で位置を示す。
//   2. 誤差半径 = hacc_mm [mm] → [m] → [km] → ピクセル換算して青い輪郭円を描画。
//   3. 輪郭円半径 < HDOP_MIN_CIRCLE_RADIUS の場合は輪郭円を省略し、精度数値をテキストで表示する。
void draw_hacc_circle(double scale, uint32_t hacc_mm) {
  const int cx = BACKSCREEN_SIZE / 2;  // = 120（X は常に中央）
  const int cy = get_self_cy();        // TRACKUP=180, NORTHUP=120

  // TRACKUP: GNSS 精度に関わらず、進行方向を示す縦線は常に表示する
  if (is_trackupmode()) {
    const int shortening = 15;
    backscreen.drawFastVLine(cx,     shortening, cy - shortening - 5, COLOR_BLACK);
    backscreen.drawFastVLine(cx + 1, shortening, cy - shortening - 5, COLOR_BLACK);
  }

  const bool acc_unknown = (hacc_mm == 0xFFFFFFFFu);

  // 誤差半径: [mm] → [m] → [km] → ピクセル（四捨五入で正確な円サイズに）
  float accuracy_m = acc_unknown ? 0.0f : (hacc_mm / 1000.0f);
  int r = acc_unknown ? 0 : (int)roundf((accuracy_m / 1000.0f) * (float)scale);

  // 中心位置を示す小さい塗りつぶし青円
  backscreen.fillCircle(cx, cy, HDOP_CENTER_DOT_RADIUS, COLOR_BLUE);

  // 円半径がバックスクリーン半分を超えると画面外にはみ出して青い点だけに見えるため、
  // 大きすぎる場合もテキスト表示にフォールバックする（精度未知時もテキスト表示）。
  const int MAX_CIRCLE_R = BACKSCREEN_SIZE / 2;  // 120px

  if (!acc_unknown && r >= HDOP_MIN_CIRCLE_RADIUS && r <= MAX_CIRCLE_R) {
    // 不確かさ範囲を示す輪郭青円
    backscreen.drawCircle(cx, cy, r, COLOR_BLUE);
  } else {
    // 円が小さすぎ／大きすぎる場合、または精度未知の場合: 精度数値をテキストで表示（例: "Acc:8m" / "Acc:1.2km" / "Acc:--"）
    char buf[16];
    if (acc_unknown)
      snprintf(buf, sizeof(buf), "Acc:--");
    else if (accuracy_m < 1000.0f)
      snprintf(buf, sizeof(buf), "Acc:%.0fm", accuracy_m);
    else
      snprintf(buf, sizeof(buf), "Acc:%.1fkm", accuracy_m / 1000.0f);
    backscreen.setTextSize(1);
    backscreen.setTextColor(COLOR_BLUE, COLOR_BLACK);
    backscreen.setCursor(cx + HDOP_CENTER_DOT_RADIUS + 2, cy - 4);
    backscreen.print(buf);
  }
}

// ESKF の姿勢を画面に出してよいかを判定する。
// リプレイ中は CSV に IMU 生データ（.bin）が入っていないため ESKF には
// 「いま机の上にある本体」の姿勢しか流れてこない。再生中の飛行と全く無関係な
// ロール・ピッチ・ヨーが出てしまい誤解を招くので、リプレイ中はまとめて非表示にする。
// （将来 .bin まで再生できるようにしたら、この判定を外せばよい）
// デモモード用の疑似風。表示の確認だけが目的で、実機の推定（attitude.cpp）には触れない。
// 風速 0〜6 m/s を 24 秒周期で往復させ、風向は 30 秒で 1 回転させる。
// これで 3 色すべてと全方位を机の上で一通り確認できる。
// ※ ESKF が収束していないと draw_eskf_attitude() 自体が描かれないので、
//   GNSS の入る場所（屋外・窓際）でデモを動かすこと。
static bool demo_wind(float &speed_mps, float &dir_to_deg) {
  const uint32_t ms = millis();
  speed_mps  = 3.0f * (1.0f - cosf((float)(ms % 24000u) * (2.0f * (float)M_PI / 24000.0f)));
  dir_to_deg = (float)(ms % 30000u) * (360.0f / 30000.0f);
  return true;
}

// デモ用の機首方位（真方位）。デモの疑似風と対地速度から偏流角を作るので、
// 風の矢印の向きと機首の振れが連動して見え、デモとして自然になる。
//   対気速度ベクトル = 対地速度ベクトル - 風ベクトル、その向きが機首方位。
// 実際の偏流角は横風が強いと 60 度近くになるが、デモの見た目としては大きすぎるので
// DEMO_CRAB_MAX_DEG に制限する。
static bool demo_heading(float &yaw_deg) {
  float ws, wd;
  if (!demo_wind(ws, wd)) return false;
  const float trk = (float)get_gnss_truetrack();
  float vg = (float)get_gnss_mps();
  if (vg < 1.0f) vg = 1.0f;
  const float te = vg * sinf(deg2rad(trk)) - ws * sinf(deg2rad(wd));
  const float tn = vg * cosf(deg2rad(trk)) - ws * cosf(deg2rad(wd));
  float crab = atan2f(te, tn) * 180.0f / (float)M_PI - trk;
  while (crab >  180.0f) crab -= 360.0f;
  while (crab < -180.0f) crab += 360.0f;
  if (crab >  DEMO_CRAB_MAX_DEG) crab =  DEMO_CRAB_MAX_DEG;
  if (crab < -DEMO_CRAB_MAX_DEG) crab = -DEMO_CRAB_MAX_DEG;
  yaw_deg = trk + crab;
  return true;
}

// 表示に使うヨー（真方位）と、その 95% 精度。
// デモは疑似値、リプレイは記録値、通常は ESKF の推定値。ここに集約して、
// 自機アイコンの向き・ヨー数値・偏流点線・信頼度判定が食い違わないようにする。
static bool eskf_display_yaw(float &yaw_deg) {
  if (is_demo_active()) return demo_heading(yaw_deg);
  // ★ 無線のミラー中は受信した機体の姿勢を出す。姿勢エンジン本体は触らないので、
  //   受信機自身の較正やロールトリムは無傷のまま（link.cpp のコメント参照）。
  if (link_mirror_active()) { float a; return link_get_yaw(yaw_deg, a); }
  if (getReplayMode())  { float a; return get_replay_yaw(yaw_deg, a); }
  if (!attitude_ready()) return false;
  float r, p;
  attitude_get_euler(r, p, yaw_deg);
  return true;
}
static bool eskf_display_yaw_acc(float &acc95) {
  if (is_demo_active()) { acc95 = DEMO_YAW_ACC95_DEG; return true; }
  if (link_mirror_active()) { float y; return link_get_yaw(y, acc95); }
  if (getReplayMode())  { float y; return get_replay_yaw(y, acc95); }
  if (!attitude_ready()) return false;
  acc95 = attitude_get_yaw_acc95_deg();
  return true;
}

bool eskf_display_enabled() {
  // ミラー中は「受信データに姿勢が載っているか」で判断する。**自機のマスタースイッチは見ない**
  // （2026-10-27）。画面に出しているのは機体の姿勢で、受信機の ESKF を OFF にしていても
  // 機体の姿勢は見たい。送信機が OFF なら姿勢を送ってこない（link_push_telemetry）ので出ない。
  if (link_mirror_active()) { float r, p; return link_get_attitude(r, p); }
  // マスタースイッチ。OFF なら地図上の姿勢表示は一切出さない（リプレイ含む）。
  // 表示系はすべてこの関数を通るので、ここ 1 か所で塞げる。
  if (!attitude_get_rpy_enabled()) return false;
  // リプレイ中は IMU 生データ（.bin）を再生しないので実機 ESKF の値は使えないが、
  // 飛行 CSV（と受信ログ）に姿勢の列があれば当時の値を再現できる。
  if (getReplayMode()) {
    float r, p;
    return get_replay_attitude(r, p);
  }
  return attitude_ready();
}

// 「いま画面に出している姿勢」が較正のやり直しを必要としているか。
// ★ **表示の供給元 3 系統すべてを面倒見ること。** 判断の対象は
//   *この装置の ESKF* ではなく *画面に出ている数字の出どころ* である。
//   以前は `attitude_needs_apply()`（自機）を直接見ていたため、
//   **ミラー中のボート側が、機体は健全なのに「較正しろ」と出していた**
//   （逆に機体が未較正でもボートが健全なら警告が消え、**出したい警告が出ない**）。
//   送信機の needs_apply は LINK_ST_NEEDS_APPLY で運んである
//   （link_proto.h の status 設計「受信側から知りようがない送信機自身の健康状態」）。
//   リプレイ中は false。記録済みの姿勢に、いまの較正状態は関係ない
//   （手元で傾けて OFF MOUNT になっても、その飛行時には起きていない警告になる）。
//   音のほうは `loop()` の地上判定が `!link_mirror_active()` で既に塞いである。
static bool eskf_display_needs_apply() {
  if (link_mirror_active()) return (link_sender_status() & LINK_ST_NEEDS_APPLY) != 0;
  if (getReplayMode())      return false;
  return attitude_needs_apply();
}

// 地上の姿勢チェック（.ino の ground_check_tick）が「いま鳴らしている」状態か。pitch=false はロール。
// 音声（roll_check / pitch_check）が鳴っても、画面のどの値が何度ずれているのか分からなかった
// （ロールの赤はバンク警告の 4 度で、地上チェックの 3 度とは別。ピッチは色が変わらなかった）。
// そこで鳴らしている間は、その値を赤にして許容範囲を添える。
// ★ **供給元 3 系統**（eskf_display_needs_apply と同じ理由）。ミラー中は送信機の status
//   （LINK_ST_GROUND_*。受信機も同じ音声を鳴らしている）、リプレイ中は出さない。
//   判定はここに書き写さず、.ino の結果を読むだけ。
extern bool  ground_roll_warn_active, ground_pitch_warn_active;
extern float ground_roll_ok_lo, ground_roll_ok_hi, ground_pitch_ok_lo, ground_pitch_ok_hi;
static bool ground_warn_shown(bool pitch) {
  if (link_mirror_active())
    return (link_sender_status() & (pitch ? LINK_ST_GROUND_PITCH : LINK_ST_GROUND_ROLL)) != 0;
  if (getReplayMode()) return false;
  return pitch ? ground_pitch_warn_active : ground_roll_warn_active;
}

// 「いま画面に出している姿勢・風」が、GNSS 速度の裏付けを失っているか。
// ★ **供給元 3 系統すべてを面倒見ること**（eskf_display_needs_apply と同じ理由）。
//   判断の対象は *この装置* ではなく *画面に出ている数字の出どころ* である。
//   ここに attitude_gnss_vel_fresh() を直接書くと、**ミラー中のボートが
//   自分の GNSS の都合で機体の値に取り消し線を引く**（CLAUDE.md
//   「ミラー中に自機の状態を混ぜない」）。
// ★ リプレイ中は false。記録済みの値に「いまの鮮度」は関係ない
//   （当時は出ていた値なので、取り消すと当時の画面の再現でなくなる）。
// GNSS の速度の状態（表示用。供給元ごとに答える）。2026-11-13 に「YAW ALIGN」を分けた。
//   EGS_NO_GNSS   … 橙「NO GNSS」。GNSS の速度が来ていない（ロール・ピッチの錨が無い）
//   EGS_YAW_ALIGN … 黄「YAW ALIGN」。GNSS は来ているが、向き（ヨー）が決まっていない・確かめ待ちで、速度を使えていない。
//                   磁気センサーが無いので、向きは 2〜3m/s 以上で動くまで決まらない。**故障ではない**（止まっている間は
//                   重力で水平を取っているのでロール・ピッチは正しい）。以前は橙「NO GNSS」と出ていて、準備完了の
//                   読み上げと食い違い、不具合に見えた
// ★ ミラー中は送信機の状態。送信機の内部の状態は電波に載らないので、送信機の GNSS 断・fix と、送信機のヨー精度
//   （向きが決まっていないと 180°）で見る。以前は向き待ちの機体が「NO GNSS」なのに、受信機は「GROUND」だった。
// ★ リプレイ中は「NO GNSS」は出さない（記録の再現に「いまの鮮度」は関係ない）。「YAW ALIGN」は記録したヨー精度から再現する。
enum EskfGnssState : uint8_t { EGS_OK, EGS_NO_GNSS, EGS_YAW_ALIGN };
static EskfGnssState eskf_display_gnss_state() {
  // ★ デモ中は出さない（0.992 の判断）。デモが差し替えるのは GNSS 値とヨー精度だけで
  //   姿勢と風は実センサーのままなので、屋内では**実際に錨が無い**。それでも線を
  //   引かないのは、デモが「見せるための画面」だから。
  if (is_demo_active()) return EGS_OK;
  float acc95 = 0.0f;
  const bool acc_says_aligning = eskf_display_yaw_acc(acc95) && acc95 >= ESKF_YAW_ALIGN_ACC95_DEG;
  if (link_mirror_active()) {
    if ((link_sender_status() & LINK_ST_GNSS_LOST) != 0 || !link_get_fix_ok()) return EGS_NO_GNSS;
    return acc_says_aligning ? EGS_YAW_ALIGN : EGS_OK;
  }
  if (getReplayMode()) return acc_says_aligning ? EGS_YAW_ALIGN : EGS_OK;
  if (attitude_gnss_vel_fresh()) return EGS_OK;
  if (!attitude_gnss_good_fresh()) return EGS_NO_GNSS;            // GNSS そのものが来ていない
  return attitude_yaw_aligning() ? EGS_YAW_ALIGN : EGS_NO_GNSS;   // 来ているのに使えていない理由が向きか
}
// 「NO GNSS」（橙）か。風の × もこれ。向き待ち（YAW ALIGN）は含めない
static bool eskf_display_gnss_stale() { return eskf_display_gnss_state() == EGS_NO_GNSS; }

// 「いま画面に出している対地速度・真方位」が無効か（ヘッダーと地図中央上部の TT の赤線。2 か所で同じ判定）。
// ★ **供給元ごとに答える**（上の eskf_display_gnss_stale() と同じ考え方）。
//   2026-11-10 までは衛星数 0 だけを見ていて、**GNSS の断線（衛星数は最後の値のまま残る）や
//   fix していないとき（衛星 1〜3 個）に、凍った・当てにならない GS と方位に線が引かれなかった**。
//   ・実機 … 断線・fix なし・衛星 0
//   ・ミラー … 送信機の GNSS 断線（LINK_ST_GNSS_LOST）・送信機の fix なし・衛星 0（自機の GNSS は見ない）
//   ・デモ … 衛星 0 だけ（見せるための画面）／リプレイ … 衛星 0 だけ（記録の再現。fix の列は無い）
static bool gnss_speed_track_invalid() {
  if (get_gnss_numsat() == 0) return true;
  if (is_demo_active() || getReplayMode()) return false;
  if (link_mirror_active())
    return (link_sender_status() & LINK_ST_GNSS_LOST) != 0 || !link_get_fix_ok();
  return !get_gnss_connection() || !get_gnss_fix();
}

// 取り消し線。**値は残したまま「信頼性が落ちている」ことだけを示す**ための線。
//   y_mid … 線を引く高さ（文字の縦中央）
// ★ 消さずに線を引くのは、参考情報としては読めるようにしておきたいため。
//   「出さない」にすると、GNSS が切れた瞬間に画面から消えて**何が起きたか分からない**。
static void strike_through(TFT_eSprite &spr, int x, int y_mid, int w, uint16_t col) {
  spr.drawFastHLine(x, y_mid,     w, col);
  spr.drawFastHLine(x, y_mid + 1, w, col);   // 2px。地図の上でも見えるように
}

// 測位品質（vAcc など）を「不明」として出すべきか。
// ★ **PONS Link が運ぶ測位品質は hAcc / numsat / fixOK と sAcc だけ**（link_proto.h の
//   LinkTelem。電波では 32 バイトに詰めるので安易に足せない）。vAcc は載っていない。
//   sAcc は 2026-11-20 から載る（8 発に 1 回）ので、sAcc の表示は下の gnss_sacc_shown() を通す。
//   バリオ画面の GNSS の上下速度の門の行（sAcc も出る）は自機の KF の話なので、ミラー中は引き続きここで「--」。
//   それなのに get_gnss_sacc_mmps() / get_gnss_vacc_mm() はミラーで差し替わらない
//   ので、**ミラー中は受信機自身の値がそのまま出る**。隣に並ぶ GS・高度・hAcc は
//   機体の値なので、**機体の測位品質だと読まれる**（ボートは止まっているから
//   いつも緑で、機体の測位が荒れていても気づけない）。出さずに「--」にする。
//   accessor 側で 0 を返させてはいけない。受信機の GNSS 詳細画面で自機の
//   測位品質を見たい場面があり、そこまで潰れてしまう。
// ★ リプレイ中も（2026-11-14、BUG-109）。飛行 CSV に sAcc / vAcc / DOP の列は無く、出ていたのは机の上の実機の値（または 0）で、
//   隣の GS は再生した値なので、再生した飛行の測位品質に読まれた。
bool gnss_acc_unknown() { return link_mirror_active() || getReplayMode(); }
// 「--」の理由（受信のミラーは電波に載っていない、リプレイは CSV に無い）
const char* gnss_acc_unknown_note() { return link_mirror_active() ? "(not on link)" : "(not in log)"; }

// 画面に出す sAcc。**sAcc だけは 2026-11-20 から電波に載る**（回転枠 7 の 6 ビット。lora_link/link_wire2.h）ので、
// ミラー中は機体の値を出す。vAcc は載っていないので gnss_acc_unknown() のまま。
// ★ 電波の sAcc は段で詰めてある（0.5 m/s 以上は 0.25 刻み、3.5 は「3.5 以上」）。届くのは 8 発に 1 回。
//   回転枠 7 を受けるまでと、機体の GNSS が黙っているあいだは「--」。
bool gnss_sacc_shown(float &mps, const char* &note) {
  note = "";
  if (getReplayMode()) { note = "(not in log)"; return false; }
  if (link_mirror_active()) {
    if (link_get_sacc_mps(mps)) return true;
    note = "(waiting)";
    return false;
  }
  mps = get_gnss_sacc_mmps() / 1000.0f;
  return true;
}

// ESKF のヨー（真方位）を表示・アイコン回転に使ってよいかを判定する。
// ヨーは水平加速度がある間しか可観測にならず、等速直進が続くと際限なく漂うため、
// 推定精度がしきい値以下のときだけ「機首方向」として信用する。
// 判定は 95%(2σ) で行う。1σ のまま「これ以下なら安心」と扱うと 3 回に 1 回は外れる。
bool eskf_calib_allowed() {
  if (!attitude_ready()) return false;
  // 通常は対地速度で「地上にいる」ことを確認する。
  if (!getReplayMode() && !is_demo_active() && !link_mirror_active())
    return get_gnss_mps() <= LEVEL_CALIB_MAX_MPS;
  // デモ・リプレイ・ミラー中は get_gnss_mps() が**この装置以外の速度**を返すため、
  // 実機が机の上で止まっていても「飛行中」と判定されて APPLY できなくなる。
  // ★ ミラーはさらに逆も起きる。機体がプラットホームで止まっていれば、
  //   **走っているボートの上で APPLY が通ってしまう**（較正が船の姿勢で上書きされる）。
  //   ここは自機の較正操作を許すかどうかの判断なので、機体の速度を見てはいけない。
  // GNSS が偽物なので、代わりに IMU 由来の静止判定を使う。これは再生データでは
  // 偽装できない実機の物理状態なので、飛行中に誤って較正する危険も無い。
  return attitude_is_static();
}

// 95%値としきい値の比較にヒステリシスを掛ける共通処理。
// held: 直前の判定結果（呼び出し側が保持する）。
// 入るときは limit、出るときは limit + ESKF_YAW_TRUST_HYST_DEG で判定する。
// src: 直前に判定したときの表示の供給元（呼び出し側が保持する）。
// ★ 供給元（実センサー / ミラー / リプレイ / デモ）が替わったら held を捨てる。別の機体・別の記録の
//   「直前の判定」をヒステリシスに持ち越さないため（2026-11-10 まで持ち越していた。影響はヒステリシスの幅の中だけ）。
static int yaw_display_source() {
  if (is_demo_active())     return 3;
  if (link_mirror_active()) return 1;
  if (getReplayMode())      return 2;
  return 0;
}
static bool yaw_acc_ok_hyst(float acc95, float limit, bool &held, int &src) {
  const int now_src = yaw_display_source();
  if (now_src != src) { held = false; src = now_src; }
  held = held ? (acc95 < limit + ESKF_YAW_TRUST_HYST_DEG)
              : (acc95 < limit);
  return held;
}

bool eskf_yaw_reliable() {
  // リプレイは記録された 95% 値で当時と同じ判定を再現する。しきい値は現在の設定を
  // 使うので、後からしきい値を変えて過去フライトを見直すこともできる。
  static bool held = false;
  static int  src  = -1;
  float acc95;
  if (!eskf_display_enabled() || !eskf_display_yaw_acc(acc95)) { held = false; return false; }
  return yaw_acc_ok_hyst(acc95, ESKF_YAW_TRUST_95_DEG, held, src);
}

// ヨーが「著しく信頼できる」か（95%値 < ESKF_YAW_DRIFT_95_DEG）。
// 偏流角を示す点線・風ベクトルを出してよいかの判定に使う（現在は ESKF_YAW_TRUST_95_DEG と同じ 10 度）。
static bool eskf_yaw_high_confidence() {
  static bool held = false;
  static int  src  = -1;
  float acc95;
  if (!eskf_display_enabled() || !eskf_display_yaw_acc(acc95)) { held = false; return false; }
  return yaw_acc_ok_hyst(acc95, ESKF_YAW_DRIFT_95_DEG, held, src);
}

// 自機アイコンの色。ESKF のヨーで機首を向けているときは黒、
// 単に対地進路（トラック）を向けているだけのときはグレー。
// 「いま見えている向きが機首なのかトラックなのか」を色で区別できるようにする。
// ※ ヨーの情報源が無い場合（IMU 非搭載機、姿勢ログの無いリプレイ）は
//   区別する意味が無いので従来どおり黒。ここを入れないと IMU の無い個体で
//   アイコンが永久にグレーになってしまう。
static uint16_t plane_icon_color() {
  bool have_yaw_source;
  if (link_mirror_active()) { float y, a; have_yaw_source = link_get_yaw(y, a); }
  else if (getReplayMode()) { float y, a; have_yaw_source = get_replay_yaw(y, a); }
  else                      { have_yaw_source = get_imu_ok(); }
  if (!have_yaw_source) return COLOR_BLACK;
  return eskf_yaw_reliable() ? COLOR_BLACK : COLOR_GRAY;
}

// 自機アイコン（主翼・尾翼・胴体の 3 本＝「士」の形）を任意の向きで描く。
// screen_deg: 画面の上を 0 とした時計回りの角度 [度]。
//   NORTHUP は画面上＝北なので、そのまま方位を渡せばよい。
//   TRACKUP は画面上＝対地進路なので (方位 - トラック) を渡す（＝偏流角）。
// ここを機首方位で呼べばアイコンが実際の機首を向き、トラックで呼べば従来どおり。
static void draw_plane_icon(int cx, int cy, float screen_deg, uint16_t col) {
  const float a = deg2rad(screen_deg);
  const float ca = cos(a), sa = sin(a);

  int left_wing_x  = cx - TRIANGLE_HWIDTH * 2 * ca;
  int left_wing_y  = cy - TRIANGLE_HWIDTH * 2 * sa;
  int right_wing_x = cx + TRIANGLE_HWIDTH * 2 * ca;
  int right_wing_y = cy + TRIANGLE_HWIDTH * 2 * sa;
  int left_tail_x  = cx + (-TRIANGLE_HWIDTH / 2) * ca - (0.5 * TRIANGLE_SIZE) * sa;
  int left_tail_y  = cy + (-TRIANGLE_HWIDTH / 2) * sa + (0.5 * TRIANGLE_SIZE) * ca;
  int right_tail_x = cx + (TRIANGLE_HWIDTH / 2) * ca - (0.5 * TRIANGLE_SIZE) * sa;
  int right_tail_y = cy + (TRIANGLE_HWIDTH / 2) * sa + (0.5 * TRIANGLE_SIZE) * ca;
  int body_tail_x  = cx - TRIANGLE_SIZE / 2 * sa;
  int body_tail_y  = cy + TRIANGLE_SIZE / 2 * ca;

  backscreen.drawWideLine(left_wing_x, left_wing_y, right_wing_x, right_wing_y, 3, col);
  backscreen.drawWideLine(left_tail_x, left_tail_y, right_tail_x, right_tail_y, 2, col);
  backscreen.drawWideLine(cx, cy, body_tail_x, body_tail_y, 2, col);

  // ヨーが著しく信頼できるときだけ、機首の先へ点線を伸ばす。
  // TRACKUP では画面上＝トラックなので、この点線の傾きがそのまま偏流角になる。
  // NORTHUP では針（トラック）との開きが偏流角。
  // 前方は screen_deg=0 で画面上向き＝(+sa, -ca)。
  if (eskf_yaw_high_confidence()) {
    const int step = ESKF_DRIFT_LINE_DASH_PX + ESKF_DRIFT_LINE_SKIP_PX;  // 実線 + 空白
    for (int d = ESKF_DRIFT_LINE_GAP_PX;
         d < ESKF_DRIFT_LINE_GAP_PX + ESKF_DRIFT_LINE_LEN_PX; d += step) {
      int x0 = cx + (int)lroundf(sa * d);
      int y0 = cy - (int)lroundf(ca * d);
      int x1 = cx + (int)lroundf(sa * (d + ESKF_DRIFT_LINE_DASH_PX));
      int y1 = cy - (int)lroundf(ca * (d + ESKF_DRIFT_LINE_DASH_PX));
      backscreen.drawWideLine(x0, y0, x1, y1, 2, col);
    }
  }
}

// 自機アイコンを向けるべき画面上の角度 [度]（画面の上＝0、時計回り）。
// ESKF のヨーが信頼できるときだけ機首方位に合わせる。横風があるとトラックと機首は
// 偏流角のぶんずれるので、信頼できないヨーで回すと逆に誤解を招く。
// 信頼できないときは従来どおり対地進路（NORTHUP=ttrack、TRACKUP=画面上固定）。
static float plane_icon_screen_deg(int ttrack) {
  float y;
  if (!eskf_yaw_reliable() || !eskf_display_yaw(y))
    return is_trackupmode() ? 0.0f : (float)ttrack;
  return is_trackupmode() ? (y - (float)ttrack) : y;
}

// ヘッダー右の大きい枠が真方位以外（平均ピッチか推定 IAS*）を出しているか（定義は draw_header の直前）。
static bool header_shows_pitch();

// TRACKUP 専用の半径縮小量 [px]。画面中央上部に "TT xxx" を出すようになり、
// 従来の半径（針の長さ nlen = 180）だと三角形の頂点が文字に届いてしまうため。
// STEER 側も一緒に縮めないと、内側へ寄った 30 度幅の三角形と誘導矢印が重なる。
#define TRACKUP_TONE_SHRINK   26
#define TRACKUP_STEER_SHRINK  24

// 旋回指示（赤いアークと誘導三角形）の遅延描画パラメータ。
// draw_triangle() が値を入れて有効化し、push_backscreen() が無線情報（船アイコン等）より
// 上のレイヤーに描いて false に戻す（draw_eskf_calib_warning と同じ仕組み）。
static bool  s_steer_overlay_valid  = false;
static int   s_steer_overlay_ttrack = 0;
static float s_steer_overlay_angle  = 0.0f;

static void draw_steer_overlay() {
  if (!s_steer_overlay_valid) return;
  const int   ttrack      = s_steer_overlay_ttrack;
  const float steer_angle = s_steer_overlay_angle;
  s_steer_overlay_valid = false;   // 次のフレームは draw_triangle() が決め直す

  if ((millis() / 1000) % 3 == 0) return;

  const int nlen = get_needle_len();  // NORTHUP=120, TRACKUP=180
  if (upward_mode == MODE_NORTHUP) {
    float tt_radians = deg2rad(ttrack);
    float arc_factor = course_warning_index / 900.0;
    if (steer_angle > 0)
      backscreen.drawArc(240/2, 240/2, (nlen-21), (nlen-23), (ttrack+180)%360, (ttrack+180+(int)(arc_factor*steer_angle))%360, COLOR_RED, COLOR_WHITE);
    else
      backscreen.drawArc(240/2, 240/2, (nlen-21), (nlen-23), (ttrack+180+(int)(arc_factor*steer_angle))%360, (ttrack+180)%360, COLOR_RED, COLOR_WHITE);

    // 約15度以上の方位違いがある場合に、指示三角形を描画する。
    if (abs(steer_angle) > 15) {
      double steer_triangle_start_rad = tt_radians + (steer_angle < 0 ? -0.1 : 0.1);
      double steer_triangle_end_rad   = tt_radians + (steer_angle < 0 ? -0.35 : 0.35);
      float x1 = (nlen-12) * sin(steer_triangle_start_rad) + 240/2;
      float y1 = (nlen-12) * -cos(steer_triangle_start_rad) + 240/2;
      float x2 = (nlen-32) * sin(steer_triangle_start_rad) + 240/2;
      float y2 = (nlen-32) * -cos(steer_triangle_start_rad) + 240/2;
      float x3 = (nlen-22) * sin(steer_triangle_end_rad) + 240/2;
      float y3 = (nlen-22) * -cos(steer_triangle_end_rad) + 240/2;
      backscreen.fillTriangle(x1, y1, x2, y2, x3, y3, COLOR_RED);
    }
    if (abs(steer_angle) > 55) {
      double steer_triangle_start_rad = tt_radians + (steer_angle < 0 ? -0.7 : 0.7);
      double steer_triangle_end_rad   = tt_radians + (steer_angle < 0 ? -0.95 : 0.95);
      float x1 = (nlen-12) * sin(steer_triangle_start_rad) + 240/2;
      float y1 = (nlen-12) * -cos(steer_triangle_start_rad) + 240/2;
      float x2 = (nlen-32) * sin(steer_triangle_start_rad) + 240/2;
      float y2 = (nlen-32) * -cos(steer_triangle_start_rad) + 240/2;
      float x3 = (nlen-22) * sin(steer_triangle_end_rad) + 240/2;
      float y3 = (nlen-22) * -cos(steer_triangle_end_rad) + 240/2;
      backscreen.fillTriangle(x1, y1, x2, y2, x3, y3, COLOR_RED);
    }
    if (abs(steer_angle) > 100) {
      double steer_triangle_start_rad = tt_radians + (steer_angle < 0 ? -1.3 : 1.3);
      double steer_triangle_end_rad   = tt_radians + (steer_angle < 0 ? -1.55 : 1.55);
      float x1 = (nlen-12) * sin(steer_triangle_start_rad) + 240/2;
      float y1 = (nlen-12) * -cos(steer_triangle_start_rad) + 240/2;
      float x2 = (nlen-32) * sin(steer_triangle_start_rad) + 240/2;
      float y2 = (nlen-32) * -cos(steer_triangle_start_rad) + 240/2;
      float x3 = (nlen-22) * sin(steer_triangle_end_rad) + 240/2;
      float y3 = (nlen-22) * -cos(steer_triangle_end_rad) + 240/2;
      backscreen.fillTriangle(x1, y1, x2, y2, x3, y3, COLOR_RED);
    }
  } else if (upward_mode == MODE_TRACKUP) {
    const int cy   = BACKSCREEN_SIZE * 3 / 4;  // = 180
    // 30 度幅の三角形と重ならないよう、こちらも内側へ寄せる
    const int slen = nlen - TRACKUP_STEER_SHRINK;
    float arc_factor = course_warning_index / 900.0;
    // drawArcの座標系: 0°=6時方向（画面下）、時計回り。機首方向（画面上）= drawArc 180°
    if (steer_angle > 0)
      backscreen.drawArc(240/2, cy, (slen-21), (slen-23), 180, (180 + (int)(arc_factor*steer_angle)) % 360, COLOR_RED, COLOR_WHITE);
    else
      backscreen.drawArc(240/2, cy, (slen-21), (slen-23), (360 + 180 + (int)(arc_factor*steer_angle)) % 360, 180, COLOR_RED, COLOR_WHITE);

    // 誘導三角形: 機首=0ラジアン（画面上）を基準に offset。NORTHUPの tt_radians に相当
    if (abs(steer_angle) > 15) {
      double steer_triangle_start_rad = (steer_angle < 0 ? -0.1 : 0.1);
      double steer_triangle_end_rad   = (steer_angle < 0 ? -0.35 : 0.35);
      float x1 = (slen-12) * sin(steer_triangle_start_rad) + 240/2;
      float y1 = (slen-12) * -cos(steer_triangle_start_rad) + cy;
      float x2 = (slen-32) * sin(steer_triangle_start_rad) + 240/2;
      float y2 = (slen-32) * -cos(steer_triangle_start_rad) + cy;
      float x3 = (slen-22) * sin(steer_triangle_end_rad) + 240/2;
      float y3 = (slen-22) * -cos(steer_triangle_end_rad) + cy;
      backscreen.fillTriangle(x1, y1, x2, y2, x3, y3, COLOR_RED);
    }
    if (abs(steer_angle) > 55) {
      double steer_triangle_start_rad = (steer_angle < 0 ? -0.7 : 0.7);
      double steer_triangle_end_rad   = (steer_angle < 0 ? -0.95 : 0.95);
      float x1 = (slen-12) * sin(steer_triangle_start_rad) + 240/2;
      float y1 = (slen-12) * -cos(steer_triangle_start_rad) + cy;
      float x2 = (slen-32) * sin(steer_triangle_start_rad) + 240/2;
      float y2 = (slen-32) * -cos(steer_triangle_start_rad) + cy;
      float x3 = (slen-22) * sin(steer_triangle_end_rad) + 240/2;
      float y3 = (slen-22) * -cos(steer_triangle_end_rad) + cy;
      backscreen.fillTriangle(x1, y1, x2, y2, x3, y3, COLOR_RED);
    }
    if (abs(steer_angle) > 100) {
      double steer_triangle_start_rad = (steer_angle < 0 ? -1.3 : 1.3);
      double steer_triangle_end_rad   = (steer_angle < 0 ? -1.55 : 1.55);
      float x1 = (slen-12) * sin(steer_triangle_start_rad) + 240/2;
      float y1 = (slen-12) * -cos(steer_triangle_start_rad) + cy;
      float x2 = (slen-32) * sin(steer_triangle_start_rad) + 240/2;
      float y2 = (slen-32) * -cos(steer_triangle_start_rad) + cy;
      float x3 = (slen-22) * sin(steer_triangle_end_rad) + 240/2;
      float y3 = (slen-22) * -cos(steer_triangle_end_rad) + cy;
      backscreen.fillTriangle(x1, y1, x2, y2, x3, y3, COLOR_RED);
    }
  }
}

void draw_triangle(int ttrack,float steer_angle) {
  // Core0 スタック残量を計測。
  // draw_triangle() は drawWideLine を最も多く呼ぶ関数であり、
  // TFT_eSPI の drawWideLine が大量のスタックを消費するため、
  // その直前がスタック消費のピーク（5 秒に 1 回出力）。
  DEBUG_STACK_C0("draw_triangle");
  // 赤い旋回アークと誘導三角形は、無線情報（船アイコン等）より上のレイヤーに出すため
  // ここではパラメータだけ覚えて push_backscreen() 内の draw_steer_overlay() で描く。
  s_steer_overlay_valid  = true;
  s_steer_overlay_ttrack = ttrack;
  s_steer_overlay_angle  = steer_angle;

  float tt_radians = deg2rad(ttrack);
  const int nlen = get_needle_len();  // NORTHUP=120, TRACKUP=180
  if (upward_mode == MODE_NORTHUP) {
    // 最後のtrack音声が流れた時の、true track　方向を基準に、15度左・右・中央の3点を計算して三角形を描画する。
    // あくまでtrue trackの変化に気づくための表示であって、目標方位ではない。
    float tone_left = deg2rad(last_tone_tt-15);
    float tone_right = deg2rad(last_tone_tt+15);
    float tone_center = deg2rad(last_tone_tt);
    float x1 = (nlen-6) * sin(tone_left) + BACKSCREEN_SIZE/2;
    float y1 = (nlen-6) * -cos(tone_left) + BACKSCREEN_SIZE/2;
    float x2 = (nlen-6) * sin(tone_right) + BACKSCREEN_SIZE/2;
    float y2 = (nlen-6) * -cos(tone_right) + BACKSCREEN_SIZE/2;
    float x3 = (nlen) * sin(tone_center) + BACKSCREEN_SIZE/2;
    float y3 = (nlen) * -cos(tone_center) + BACKSCREEN_SIZE/2;
    if(trackwarning_until < millis()){
      backscreen.drawTriangle(x1,y1,x2,y2,x3,y3, COLOR_BLACK);
    }else{
      backscreen.fillTriangle(x1,y1,x2,y2,x3,y3, blink_1s()?COLOR_RED:COLOR_BLACK);
    }
    
    // 機体アイコン。NORTHUP は画面上＝北なので、そのまま方位を渡す。
    // ヨーが信頼できるときは機首方位、できないときは従来どおり ttrack で描かれる。
    draw_plane_icon(BACKSCREEN_SIZE / 2, BACKSCREEN_SIZE / 2,
                    plane_icon_screen_deg(ttrack), plane_icon_color());

    // Needle (True Track)
    backscreen.drawWideLine(240/2+sin(tt_radians)*9, 240/2-cos(tt_radians)*9, 120+sin(tt_radians)*nlen, 120-cos(tt_radians)*nlen, 5,COLOR_BLACK);
    
  }
  if (upward_mode == MODE_TRACKUP) {
    // TRACKUP モードでは自機Y位置を画面下寄り（3/4）に表示する
    const int cy = BACKSCREEN_SIZE * 3 / 4;  // = 180（X は常に BACKSCREEN_SIZE/2 = 120）

    // ── 進行方向の縦線（常に画面上＝対地進路）──
    // TRACKUP では地図が回転して対地進路が常に画面上を向く。この線は進路そのものなので
    // 機首が振れても回さない（機首とのズレ＝偏流角がアイコンとの角度差で見える）。
    // 画面中央上部の "TT xxx"（NM_FONT_MEDIUM、高さ約24px）の下から始める。
    // ヘッダーがトラックを出しているときは中央の TT が無いので、その分だけ上へ伸ばせる。
    int shortening = header_shows_pitch() ? 28 : 16;
    backscreen.drawFastVLine(240 / 2,     shortening, cy - shortening - 5, COLOR_BLACK);
    backscreen.drawFastVLine(240 / 2 + 1, shortening, cy - shortening - 5, COLOR_BLACK);

    // ── 機体アイコン ──
    // ヨーが信頼できるときは (機首方位 - トラック) だけ傾けて実際の機首方向に合わせる。
    // 信頼できないときは 0（画面上向き）になり、従来の固定表示と同じになる。
    draw_plane_icon(BACKSCREEN_SIZE / 2, cy, plane_icon_screen_deg(ttrack), plane_icon_color());

    // ── True Track 維持針（last_tone_tt: 最後にトーンが鳴った時点のTT方向）──
    // TRACKUPでは機首=画面上=0°なので、last_tone_tt の画面上の角度は (last_tone_tt - ttrack)
    // 画面中央上部の "TT xxx" と重ならないよう、TRACKUP では半径を縮める
    const int tlen = nlen - TRACKUP_TONE_SHRINK;
    float screen_tone = last_tone_tt - ttrack;
    float tone_left   = deg2rad(screen_tone - 15);
    float tone_right  = deg2rad(screen_tone + 15);
    float tone_center = deg2rad(screen_tone);
    float tx1 = (tlen-6) * sin(tone_left)   + BACKSCREEN_SIZE/2;
    float ty1 = (tlen-6) * -cos(tone_left)  + cy;
    float tx2 = (tlen-6) * sin(tone_right)  + BACKSCREEN_SIZE/2;
    float ty2 = (tlen-6) * -cos(tone_right) + cy;
    float tx3 = tlen     * sin(tone_center) + BACKSCREEN_SIZE/2;
    float ty3 = tlen     * -cos(tone_center)+ cy;
    if (trackwarning_until < millis()) {
      backscreen.drawTriangle(tx1,ty1,tx2,ty2,tx3,ty3, COLOR_BLACK);
    } else {
      backscreen.fillTriangle(tx1,ty1,tx2,ty2,tx3,ty3, blink_1s()?COLOR_RED:COLOR_BLACK);
    }
  }
}



// A→B 方向の B 側を distance km 延長した点 C を計算する（球面上の Vincenty 近似）。
// B で見た A→B の方位を反転させて（+PI）B 基準の正確な方向を求める。
// 目的地の「手前」や「飛び越した先」の座標計算に使用する。
void calculatePointC(double lat1, double lon1, double lat2, double lon2, double distance, double& lat3, double& lon3) {
  const double R = 6371.0;  // Radius of the Earth in kilometers
  lat1 = deg2rad(lat1);
  lon1 = deg2rad(lon1);
  lat2 = deg2rad(lat2);
  lon2 = deg2rad(lon2);

  double d = distance / R;  // Distance in radians
  //Note  PointA and PointB should be reversed and PI be added in order to accurately calculate angle at pointB since bearing is not the same at pointA and pointB if they are far apart.
  //And we want the bearing at pointB.
  double bearing = calculateTrueCourseRad(lat2, lon2,lat1, lon1)+PI;
  lat3 = asin(sin(lat2) * cos(d) + cos(lat2) * sin(d) * cos(bearing));
  lon3 = lon2 + atan2(sin(bearing) * sin(d) * cos(lat2), cos(d) - sin(lat2) * sin(lat3));

  lat3 = rad2deg(lat3);
  lon3 = rad2deg(lon3);

}


// A から A→B 方向へ distance km 進んだ点 D を計算する（calculatePointC とは始点が異なる）。
// A と B が同一点の場合は方位が未定義のためスキップする。
// 目的地が画面外にある場合に画面端付近の仮想点を計算し、矢印を描画するために使う。
void calculatePointD(double lat1, double lon1, double lat2, double lon2, double distance, double& lat3, double& lon3) {
  const double R = 6371.0;  // Radius of the Earth in kilometers
  lat1 = deg2rad(lat1);
  lon1 = deg2rad(lon1);
  lat2 = deg2rad(lat2);
  lon2 = deg2rad(lon2);

  double d = distance / R;  // Distance in radians

  if (lat1 == lat2 && lon1 == lon2) {
    // 方位が定義できない。**出力を必ず埋めてから返すこと。**
    // 以前は書かずに return していたので、呼び出し側が渡している未初期化の
    // ローカル変数がそのまま画面座標に化けた（現状この経路には入らないが、
    // 入った瞬間に誘導線が明後日へ飛ぶ形だった）。始点をそのまま返す。
    DEBUG_PLN(20250424,"Error: Points A and B are the same. Bearing is undefined.");
    lat3 = rad2deg(lat1);
    lon3 = rad2deg(lon1);
    return;
  }
  double bearing = calculateTrueCourseRad(lat1, lon1, lat2, lon2);

  lat3 = asin(sin(lat1) * cos(d) + cos(lat1) * sin(d) * cos(bearing));
  lon3 = lon1 + atan2(sin(bearing) * sin(d) * cos(lat1), cos(d) - sin(lat1) * sin(lat3));


  lat3 = rad2deg(lat3);
  lon3 = rad2deg(lon3);

}

// 始点 (lat1,lon1) から方位 bearing_rad（北基準・時計回り・ラジアン）へ
// distance km 進んだ点を計算する。calculatePointD の「方位を外から与える版」。
// 2 点から方位を求めるのではなく方位そのものを指定したい場合（センターライン等）に使う。
void calculatePointFromBearing(double lat1, double lon1, double bearing_rad, double distance, double& lat2, double& lon2) {
  const double R = 6371.0;  // Radius of the Earth in kilometers
  lat1 = deg2rad(lat1);
  lon1 = deg2rad(lon1);

  double d = distance / R;  // Distance in radians

  lat2 = asin(sin(lat1) * cos(d) + cos(lat1) * sin(d) * cos(bearing_rad));
  lon2 = lon1 + atan2(sin(bearing_rad) * sin(d) * cos(lat1), cos(d) - sin(lat1) * sin(lat2));

  lat2 = rad2deg(lat2);
  lon2 = rad2deg(lon2);
}

// FLYAWAY モード用の描画。目的地から「離れていく」方向への矢印を描く。
// 1. draw_flyinto() で目的地への基本矢印を描画する。
// 2. 目的地から「自機方向→その先」へのマゼンタ線を追加し、「飛び越した先」を示す。
void draw_flyawayfrom(double dest_lat,double dest_lon, double center_lat, double center_lon, float scale, float up) {
  draw_flyinto(dest_lat,dest_lon,center_lat,center_lon,scale,up,1);

  double lat3, lon3;
  double distance = 200 / scale;  //画面外に出ればよいので適当な距離を設定。
  calculatePointC(dest_lat, dest_lon, center_lat, center_lon, distance, lat3, lon3);
  cord_tft targetpoint = latLonToXY(lat3, lon3, center_lat, center_lon, scale, up);
  // 自機位置からtargetpoint（目的地と逆方向・画面外）へ太線を引く。
  // 細線は draw_flyinto() が目的地→自機間を描画済み。
  draw_clipped_wideline(BACKSCREEN_SIZE/2, get_self_cy(), targetpoint.x, targetpoint.y, 5, COLOR_MAGENTA);
}

// FLYINTO 拡張版。目的地が画面外の場合は仮想点を計算して矢印の終点に使う。
// 目的地が画面内の場合は目的地の「先」まで線を延長して通過線も描画する（draw_flyinto と異なる点）。
// 画面外オーバーフロー対策: goal の座標が int 範囲を超えると処理が重くなるため、
//   distance = 200/scale px 相当の仮想点を calculatePointD で求めて代替する。
void draw_flyinto2(double dest_lat, double dest_lon, double center_lat, double center_lon, float scale, float up,int thickness) {
  cord_tft goal = latLonToXY(dest_lat, dest_lon, center_lat, center_lon, scale, up);
  if (goal.isOutsideTft()) {
    //scaleがとても大きい場合、goal.x,goal.yがオーバーフローする。
    //そのまま描画すると処理落ちするので、適度な座標を計算し直す必要がある。
    double distance = 200 / scale;  //画面外に出ればよいので適当な距離を設定。
    double newlat, newlon;
    calculatePointD(center_lat, center_lon, dest_lat, dest_lon, distance, newlat, newlon);
    goal = latLonToXY(newlat, newlon, center_lat, center_lon, scale, up);
    draw_clipped_wideline(240 / 2, get_self_cy(), goal.x, goal.y, thickness, COLOR_MAGENTA);
  }else{
    draw_clipped_wideline(240 / 2, get_self_cy(), goal.x, goal.y, thickness, COLOR_MAGENTA);
    double distance = 200 / scale;  //画面外に出ればよいので適当な距離を設定。
    double newlat, newlon;
    //
    calculatePointC(dest_lat, dest_lon, center_lat, center_lon, -distance, newlat, newlon);
    cord_tft outside_tft = latLonToXY(newlat, newlon, center_lat, center_lon, scale, up);
    draw_clipped_wideline(goal.x, goal.y, outside_tft.x, outside_tft.y, 2, COLOR_MAGENTA);
  }
}

// 自機位置（画面中央）から目的地への誘導線（マゼンタの太線）を描画する。
// 目的地が画面外の場合: calculatePointD で画面端付近の仮想点を求めて矢印の向きを示す。
// thickness パラメータで線の太さを調整できる（通常 = 1、強調時 = 5）。
void draw_flyinto(double dest_lat, double dest_lon, double center_lat, double center_lon, float scale, float up,int thickness) {
  cord_tft goal = latLonToXY(dest_lat, dest_lon, center_lat, center_lon, scale, up);
  if (goal.isOutsideTft()) {
    //scaleがとても大きい場合、goal.x,goal.yがオーバーフローする。
    //そのまま描画すると処理落ちするので、適度な座標を計算し直す必要がある。
    double distance = 200 / scale;  //画面外に出ればよいので適当な距離を設定。
    double newlat, newlon;
    calculatePointD(center_lat, center_lon, dest_lat, dest_lon, distance, newlat, newlon);
    goal = latLonToXY(newlat, newlon, center_lat, center_lon, scale, up);
  }
  draw_clipped_wideline(240 / 2, get_self_cy(), goal.x, goal.y, thickness, COLOR_MAGENTA);
}


// 航跡の 2 点が TRACK_BREAK_M 以上離れているか（その間には線を引かない）。
// 数百 m の判定なので正距円筒近似で足りる。点ごとに三角関数を呼ばないよう、
// 経度 1 度あたりの長さ m_per_deg_lon は呼び出し側で 1 回だけ求めて渡す。
static bool track_gap(float lat0, float lon0, float lat1, float lon1, float m_per_deg_lon) {
  const float dy = (lat1 - lat0) * 111320.0f;
  const float dx = (lon1 - lon0) * m_per_deg_lon;
  return dx * dx + dy * dy > TRACK_BREAK_M * TRACK_BREAK_M;
}

// LatLonManager に蓄積されたフライトトラックを backscreen に描画する。
// どちらの航跡か（ミラー中は送信機の分、それ以外は自機の分）は gnss_track_shown() が決める（gnss.cpp）。
// 最新座標（getData(0)）から自機位置（画面中央）への緑線を引き、
// その後 getData(i) → getData(i+1) を順に繋いでトラック履歴を表示する。
// ★ 隣り合う点が TRACK_BREAK_M 以上離れていたら、その間だけ線を引かない。
//   GNSS が不安定な所やトンネルの出入りで fix が遠くへ跳ぶと、跳んだ点へ向かう線が
//   画面を横切っていた。点は記録したままなので、線が切れて見えるだけ。
void draw_track(double center_lat, double center_lon, float scale, float up) {
  LatLonManager &trk = gnss_track_shown();
  int sizetrack = trk.getCount();
  if(sizetrack <= 0){
    return;
  }
  const float m_per_deg_lon = 111320.0f * cosf((float)deg2rad(center_lat));
  //latest
  Coordinate c0 = trk.getData(0);
  cord_tft p0 = latLonToXY(c0.latitude, c0.longitude, center_lat, center_lon, scale, up);
  

  // いまの位置（画面中央）が跳んだ点のときも、最新の記録点から線を引かない
  if((p0.x != BACKSCREEN_SIZE/2 || p0.y != get_self_cy()) &&
     !track_gap(c0.latitude, c0.longitude, (float)center_lat, (float)center_lon, m_per_deg_lon)){
    draw_map_line(p0.x,p0.y,BACKSCREEN_SIZE/2,get_self_cy(),2,COLOR_GREEN);
  }

  // ★ 1 点につき 1 回だけ座標変換する。以前は getData(i) と getData(i+1) を
  //   毎回それぞれ変換していたので、各点が 2 回ずつ変換されていた。
  //   前回の変換結果を持ち回れば半分で済む。
  if(c0.latitude == 0 && c0.longitude == 0){
    DEBUGW_PLN(20250510,"ERR lat lon 0");
    return;
  }
  cord_tft prev = p0;
  Coordinate prevc = c0;
  for (int i = 0; i < sizetrack-1; i++) {
    // ★ 1 点ごとに IMU を引き取る（2026-11-11〜。CLAUDE.md「IMU の読み出しを飢えさせない」）。
    //   航跡は最大 MAX_TRACK_CORDS（500）点で、1 点ごとに座標変換と太さ 2 の線を引くので、
    //   地図と同じく描き直しの間 Core0 を止める側にいる。周期内なら時刻を見て戻るだけなので軽い。
    imu_service_if_due();
    Coordinate c1 = trk.getData(i+1);
    if(c1.latitude == 0 && c1.longitude == 0){
      DEBUGW_PLN(20250510,"ERR lat lon 0");
      break;
    }

    cord_tft cur = latLonToXY(c1.latitude, c1.longitude, center_lat, center_lon, scale, up);
    //Only if cordinates are different.
    if ((prev.x != cur.x || prev.y != cur.y) &&
        !track_gap(prevc.latitude, prevc.longitude, c1.latitude, c1.longitude, m_per_deg_lon)) {
      draw_map_line(prev.x,prev.y,cur.x,cur.y,2,COLOR_GREEN);
    }
    prev  = cur;
    prevc = c1;
  }
}


// ============================================================
//  受信モード：ボート自身の位置
// ============================================================
// ミラー中の地図は**機体**を中心に描くので、ボート自身は地図上に存在しない。
// 追走ボートにとっては「機体と自分がどれだけ離れているか」が一番知りたい情報なので、
// 自分の位置だけを小さな点として重ねる（docs/pons_link.md §5）。
//
//   ・3px の点。機体マーカーより明らかに小さくして、主役を取らないようにする
//   ・2m/s 以上で進んでいるときだけ進行方向へ短い線を伸ばす。
//     停船中の GNSS トラックは方位がでたらめなので、出すとかえって誤解を招く
//   ・色は明るい緑。飛行軌跡（濃い緑）と重なっても見分けられるようにする
void draw_own_position_marker(double center_lat, double center_lon, float scale, float up) {
  if (!link_mirror_active()) return;      // ミラーしていないなら自機＝画面中央なので不要

  double lat, lon, gs, track;
  if (!gnss_get_own_fix(lat, lon, gs, track)) return;

  cord_tft p = latLonToXY(lat, lon, center_lat, center_lon, scale, up);
  if (p.isOutsideTft()) return;           // 画面外。端に寄せて描くと位置を誤読させる

  if (gs >= OWNPOS_TRACK_MIN_MPS) {
    // 画面の上方向は up[deg]。地図と同じ回転をかける。
    const float rad = radians(track - up);
    const int ex = p.x + (int)lround(sinf(rad) * OWNPOS_TRACK_LEN_PX);
    const int ey = p.y - (int)lround(cosf(rad) * OWNPOS_TRACK_LEN_PX);
    backscreen.drawLine(p.x, p.y, ex, ey, COLOR_OWNPOS);
  }
  backscreen.fillCircle(p.x, p.y, OWNPOS_DOT_R, COLOR_OWNPOS);
}

// SD カードの mapdata.csv から読み込んだ追加ポリゴン（extramaps[]）を描画する。
// ポリゴンの最初の座標点が現在位置から 1°×1° 以内にある場合のみ描画する（遠方の不要描画を省略）。
// ポリゴンの描画色はマップ名の先頭文字で決まる:
//   r=赤, o=オレンジ, g=明るいグレー, m=マゼンタ, c=シアン, b=青, その他=緑
// 地図名の先頭 1 文字で描画色を決める。SD の mapdata.csv と内蔵ポリゴンで
// 同じ規則を使うため、ここに集約してある。
//   r=赤 / o=オレンジ / g=グレー / m=マゼンタ / c=シアン / b=青 / それ以外=緑
uint16_t mapdata_color(const char* name) {
  switch (name[0]) {
    case 'r': return COLOR_RED;
    case 'o': return COLOR_ORANGE;
    case 'g': return COLOR_BRIGHTGRAY;
    case 'm': return COLOR_MAGENTA;
    case 'c': return COLOR_CYAN;
    case 'b': return COLOR_BLUE;
    default:  return COLOR_GREEN;
  }
}

// フラッシュ内蔵のポリゴン地図（mapdatas[]）を描画する。
// SD の mapdata.csv 由来（draw_ExtraMaps）と同じ規則で描くが、
// こちらは SD が無くても・抜けても必ず表示される点が違う。
// 飛行に必須の注記はこちらに置くこと。
void draw_FlashMaps(double center_lat, double center_lon, float scale, float up) {
  for (int i = 0; i < flashmap_count; i++) {
    const mapdata* mp = flashmaps[i];
    if (mp->size <= 1) continue;
    // 描く中心から離れた地図は描かない（extramaps と同じ 1 度四方の判定）。
    // 中心は引数で見る（いまの呼び出し元は現在地を渡すので同じ値だが、別の中心で描くと食い違う）
    if (!check_within_latlon(1, 1, mp->cords[0][1], center_lat,
                             mp->cords[0][0], center_lon)) continue;
    draw_map(up, center_lat, center_lon, scale, mp, mapdata_color(mp->name));
  }
}

// 意図して直さない（2026-11-14 の監査）: SD のポリゴンは先頭の頂点で ±1° の粗いカリングだけ（ポリゴンごとの bbox は持たない。50 個までで負荷は小さい）
void draw_ExtraMaps(double center_lat, double center_lon, float scale, float up) {
  for (int i = 0; i < mapdata_count; i++) {
    if (extramaps[i].size <= 1) {
      continue;
    }
    double lon1 = extramaps[i].cords[0][0];
    double lat1 = extramaps[i].cords[0][1];
    if (check_within_latlon(1, 1, lat1, center_lat, lon1, center_lon)) {   // 中心は引数（draw_FlashMaps と同じ）
      int col = mapdata_color(extramaps[i].name);
      draw_map(up, center_lat, center_lon, scale, &extramaps[i], col);
        }
  }
}




// 起動アニメーションの地図背景。実際の地図と同じ描画関数を使う。
static void draw_startup_map(double lat, double lon, float scale) {
  draw_vectormap(lat, lon, scale, 0);
}

// backscreen の左下にソフトウェアバージョン文字列を、右上にバージョンテキストを描画する。
// 主に startup_demo_tft() のデモ画面で使用する。
void draw_version_backscreen(){
  // OpenStreetMap の帰属表示。ODbL 4.3 と OSMF Attribution Guidelines により、
  // 組み込みデバイスでも画面上への表示が必要（スプラッシュ画面での表示が認められている）。
  // 起動アニメーションの間ずっと表示されるので、この位置で要件を満たす。
  backscreen.unloadFont();
  backscreen.setTextColor(COLOR_GRAY);
  backscreen.setCursor(10, 240-34);
  backscreen.print("Map data (c) OpenStreetMap");
  backscreen.setCursor(10, 240-24);
  backscreen.print("contributors - ODbL 1.0");
  backscreen.setCursor(10, 240-12);
  backscreen.unloadFont();
  backscreen.setTextColor(COLOR_BLACK);
  backscreen.print("SOFTWARE:");
  backscreen.print(BUILDVERSION);
  backscreen.print("(Build ");
  char build_stamp[16];   // "20261125 09:10"
  format_compile_stamp(build_stamp, sizeof(build_stamp));
  backscreen.print(build_stamp);
  backscreen.print(")");

  // 160 だと "Version 7.1" の末尾 "1" が右端（240px）を超えて折り返されるため、少し左（145）に寄せる
  backscreen.setCursor(145,0);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.println(VERSION_TEXT);
}

// Arduino の map() 関数の float 版。x を [in_min, in_max] から [out_min, out_max] に線形変換する。
// startup_demo_tft() のアニメーション（スケール・座標の補間）に使用する。
float mapf(float x, float in_min, float in_max, float out_min, float out_max){
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// ---- 起動アニメーションの時刻（opening.wav に合わせてある）----
// 起動音を鳴らし始めてからの ms。opening.wav（3.93 秒）は 0〜1.7 秒がジングル、
// 2.05〜2.80 秒が高くなっていくスイープ（ズームイン）、3.10〜3.90 秒が低くなっていくスイープ（ズームアウト）。
// ★ アニメーションは**コマ数ではなく時刻で進める。** 1 コマの描画時間は地図データ（VECTORMAP_HIRES）・
//   縮尺・ファームの変更で変わる。コマ数で進めていたときは描画が遅れたぶんだけ音とずれ、
//   ズームインの最中に下がるスイープが鳴っていた。描画が遅いとコマが間引かれてカクつくだけで、音とはずれない。
//   **opening.wav を差し替えたら、ここも測り直すこと。**
static const uint32_t STARTUP_ZOOMIN_START_MS  = 2050;
static const uint32_t STARTUP_ZOOMIN_END_MS    = 2800;
static const uint32_t STARTUP_ZOOMOUT_START_MS = 3100;
static const uint32_t STARTUP_ZOOMOUT_END_MS   = 3900;
// 最後のコマを残す時間。OpenStreetMap の帰属表示（draw_version_backscreen が描いている）を
// 読める時間だけ残す。OSMF の Attribution Guidelines はスプラッシュ画面での表示を認めているが、
// 一瞬で消えると「easily readable」の要件を満たさない。
static const uint32_t STARTUP_HOLD_MS          = 3500;

// 起動画面の待ち。t0 から until_ms 経つまで、GNSS の FIFO を読み捨て（overflow 防止）、IMU を引き取る
// （CLAUDE.md「IMU の読み出しを飢えさせない」。imu_update() の途絶判定は 1 秒）。
static void startup_wait_until(uint32_t t0, uint32_t until_ms) {
  while (millis() - t0 < until_ms) {
    gnss_loop(7);
    imu_service_if_due();
    delay(10);
  }
}

// 区間 [start_ms, end_ms]（t0 からの ms）の中で、いまが何割の位置か（0〜1）。
static float startup_progress(uint32_t t0, uint32_t start_ms, uint32_t end_ms) {
  const float p = (float)(int32_t)(millis() - t0 - start_ms) / (float)(end_ms - start_ms);
  return constrain(p, 0.0f, 1.0f);
}

// 起動アニメーションの 1 コマ。描画中の IMU の引き取りは draw_vectormap() の中でやっている。
static void draw_startup_frame(double lat, double lon, float scale) {
  backscreen.fillScreen(COLOR_WHITE);
  draw_startup_map(lat, lon, scale);
  draw_pilon_takeshima_line(lat, lon, scale, 0);
  draw_pilon_takeshima_marks(lat, lon, scale, 0);
  draw_version_backscreen();
  backscreen.pushSprite(0, 52);
}

// 起動時のスプラッシュアニメーション（startup_demo_tft()）。
// 1. ロゴ（FLASH）と琵琶湖の地図を表示。自己診断を画面下部に表示。
// 2. 琵琶湖マップをズームイン（遠→近）しながら PLA 位置に移動する。
// 3. 続いてズームアウト（近→遠）しながら日本地図へ引く。
// どちらもコマ数ではなく時刻で進め、opening.wav のスイープに合わせる（STARTUP_*_MS）。
// 起動直後のタイトル。**setup_tft() の直後と startup_demo_tft() の頭の両方から呼ぶ。**
// ★ ここを setup() の早い段階で出さないと、起動画面が始まるまで**画面が真っ白**になる。
//   その間に何をしているかというと imu_setup()（SCH16T のリセット〜起動）と
//   gnss_setup() で、後者が支配的。GNSS が繋がっていないと CFG の ACK 待ちが
//   5 コマンドぶん空振りして **約 3.7 秒**かかる（log.txt の "GNSS CFG NO ACK"）。
//   GNSS が繋がっていれば ACK が即返るので、ここは 1 秒以下に縮む。
void draw_boot_title() {
  tft.fillScreen(COLOR_WHITE);
  tft.setTextColor(COLOR_RED, COLOR_WHITE);
  tft.setCursor(1, 0);
  tft.println(" Pilot Oriented");
  tft.setCursor(5, 14);
  tft.println("   Navigation System  for HPA");
  // 下段は draw_boot_diag() が上書きする。それまでの間の「生きている」表示。
  tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
  tft.setCursor(10, SCREEN_HEIGHT - 28);
  tft.print("INITIALIZING SENSORS ...");   // 画面幅に収まる長さで
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// draw_boot_progress() の1項目分を描く。PENDING はグレーで "..." のまま。
static void print_boot_check(const char* label, BootCheckState st) {
  tft.setTextColor(st == BOOT_CHECK_PENDING ? COLOR_GRAY :
                    (st == BOOT_CHECK_OK ? COLOR_GREEN : COLOR_RED), COLOR_WHITE);
  tft.print(label);
  tft.print(st == BOOT_CHECK_PENDING ? "..." : (st == BOOT_CHECK_OK ? "OK" : "NG"));
}

// setup() の間、センサーの初期化が終わった順に呼ぶ（draw_boot_title() の下段を上書きする）。
// ★ draw_boot_diag(0)（起動アニメーション中の前半ページ）もこの関数で描くので、
//   最終表示に切り替わっても文言と位置が変わらない（チラつきが無い）。
void draw_boot_progress(BootCheckState imu, BootCheckState airdata, BootCheckState gnss) {
  const int16_t y1 = SCREEN_HEIGHT - 28;   // 292
  const int16_t y2 = SCREEN_HEIGHT - 16;   // 304
  tft.fillRect(0, y1, SCREEN_WIDTH, 28, COLOR_WHITE);

  tft.setCursor(10, y1);
  BootCheckState sd = !sd_setup_complete ? BOOT_CHECK_PENDING : (good_sd() ? BOOT_CHECK_OK : BOOT_CHECK_NG);
  print_boot_check("SD:", sd);
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
  tft.print("  ");
  print_boot_check("GNSS:", gnss);

  tft.setCursor(10, y2);
  print_boot_check("MS5611:", airdata);
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
  tft.print("  ");
  // センサー名は imu_sensor_name() から取る（ログと画面で同じ名前にするため）。
  char imu_label[12];
  snprintf(imu_label, sizeof imu_label, "%s:", imu_sensor_name());
  print_boot_check(imu_label, imu);
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// 起動画面フッターの自己診断表示。**画面下端 28px（y=292〜319）だけが使える。**
// この少し下で backscreen(240x240) を y=52 に push するので、それより上へ書いても
// 毎フレーム塗り潰される。
// ★ AA フォント(NotoSansBold15)は 1 行 15px なので、この帯には **2 行しか入らない**。
//   4 項目を 1 画面に詰めるには内蔵フォント(6x8)へ落とすしかないが、実機で
//   小さすぎて読めなかった。**アニメーションが長い（約 8 秒）ことを利用して
//   前半・後半の 2 ページに分ける。**
//   phase 0 = ストレージとセンサー / phase 1 = 無線。
static void draw_boot_diag(uint8_t phase) {
  const int16_t y1 = SCREEN_HEIGHT - 28;   // 292
  const int16_t y2 = SCREEN_HEIGHT - 16;   // 304
  tft.fillRect(0, y1, SCREEN_WIDTH, 28, COLOR_WHITE);   // 前のページを消す

  if (phase == 0) {
    // ★ draw_boot_progress() に今の状態を渡すだけにする（文言と位置を 1 か所で持つ）。
    //   startup_demo_tft() の頭では Core1 の setup_sd() がまだ終わっていないことがあり、
    //   good_sd() だけで描くと正常な SD でも `SD:NG`（赤）が最大 5 秒出る。
    //   draw_boot_progress() は終わるまで `SD:...`（灰）にする。
    draw_boot_progress(get_imu_ok() ? BOOT_CHECK_OK : BOOT_CHECK_NG,
                       get_airdata_ok() ? BOOT_CHECK_OK : BOOT_CHECK_NG,
                       get_gnss_cfg_ok() ? BOOT_CHECK_OK : BOOT_CHECK_NG);
    return;
  }

  // ---- 無線（E220）----
  // ★ **「設定で OFF」と「応答しない」を色で区別する。** OFF は故障ではないので
  //   赤にしない。一緒にすると「無線を切ったまま飛ぶ」のと「無線が壊れている」が
  //   見分けられなくなる。
  // ★ CH / SF / GROUP も出す。設定を間違えて別チャンネル・別グループに送っていても
  //   飛行中の画面には何も出ないので、**飛ぶ前に目で確かめられる場所がここしかない**
  //   （docs/pons_link.md §1）。
  const uint8_t m = link_get_mode();
  int line2_end = 10;   // 2 行目の左側の文字の右端（右に寄せる VEML の表示と重ならないように）
  tft.setCursor(10, y1);
  if (m == LINK_MODE_OFF) {
    tft.setTextColor(COLOR_GRAY, COLOR_WHITE);
    tft.print("E220:--  LINK OFF");
  } else if (link_module_alive()) {
    tft.setTextColor(COLOR_GREEN, COLOR_WHITE);
    tft.printf("E220:OK  %s CH%u SF%u",
               (m == LINK_MODE_TX) ? "TX" : "RX",
               link_get_radio_ch(), e220_profile_to_sf(link_get_radio_profile()));
    tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
    tft.setCursor(10, y2);
    tft.printf("LINK GROUP: %c", link_group_letter(link_get_group()));
    line2_end = tft.getCursorX();
  } else {
    tft.setTextColor(COLOR_RED, COLOR_WHITE);
    tft.print("E220:NG  NO RESPONSE");
    tft.setCursor(10, y2);
    tft.print("[CHECK RADIO !]");   // 右に VEML の表示を入れるので短くしてある
    line2_end = tft.getCursorX();
  }

  // ---- 照度センサー（VEML7700。ケースカバー基板）。2 行目の右端 ----
  // ★ 居ないと輝度スイッチ Low で 5% 固定になり、昼間に画面が読めない（backlight.cpp）。
  //   起動時に気づけるよう、無線の結果と同じページに出す。照度は入りきるときだけ足す。
  {
    const bool ok = backlight_als_ok();
    const float lux = backlight_get_lux();
    char s[24];
    // 1 万 lx 以上は k で出す（設定画面のフッターと同じ。明るい所では 120000 lx まで出る）
    if (ok && lux >= 9999.5f)   snprintf(s, sizeof s, "VEML:OK %.0fklx", lux / 1000.0f);
    else if (ok && lux >= 0.0f) snprintf(s, sizeof s, (lux < 10.0f) ? "VEML:OK %.1flx" : "VEML:OK %.0flx", lux);
    else                        snprintf(s, sizeof s, ok ? "VEML:OK" : "VEML:NG");
    if (ok && SCREEN_WIDTH - 6 - tft.textWidth(s) < line2_end + 8) snprintf(s, sizeof s, "VEML:OK");
    tft.setTextColor(ok ? COLOR_GREEN : COLOR_RED, COLOR_WHITE);
    tft.setCursor(SCREEN_WIDTH - 6 - tft.textWidth(s), y2);
    tft.print(s);
  }
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

void startup_demo_tft() {
  draw_boot_title();
  draw_boot_diag(0);      // ★ タイトル描画直後に診断結果を表示し、GNSS等の表示が消える隙間をなくす

  
  // Core1 の setup_sd() が完了するまで待機（最大5秒）。
  // Core1 が SD を初期化中に Core0 が SD にアクセスすると SDIO バス競合でフリーズする。
  {
    unsigned long t = millis();
    while (!sd_setup_complete && millis() - t < 5000) {
      gnss_loop(7);       // 待機中も GNSS FIFO を読み捨てて overflow 防止
      imu_service_if_due();  // ★ IMU も引き取る（CLAUDE.md「IMU の読み出しを飢えさせない」）
                             //   （imu_update() の途絶判定は 1 秒。CLAUDE.md 参照）
      delay(10);
    }
  }


  // 起動音。ロゴも音声も FLASH に持っているので、SD からの読み込み依頼は不要。
  enqueueTask(createPlayWavTask("wav/opening.wav"));
  const uint32_t t0 = millis();   // ★ 以下のアニメーションの時刻（STARTUP_*_MS）はすべてここから

  // ★ **SD 異常の警告ビープは起動音とは別に鳴らす。消さないこと。**
  //   0.982 まではこれが「SD が無いときの起動音の代替」だったので、
  //   音声を FLASH へ移したときに if の else ごと消すと **SD の故障に音で
  //   気づく手段が 1 つも無くなる**（画面の赤字だけになり、起動画面を
  //   見ていなければ気づけない。飛行ログが 1 本も残らないまま飛ぶことになる）。
  //   通常トーン（solo_play=false）なので起動音の**あとではなく重なって**鳴る。
  //   それでよい。500Hz の連続ビープはオープニングの音色と紛れないし、
  //   solo_play にすると起動音そのものを潰してしまう。
  if (!good_sd()) {
    enqueueTask(createPlayMultiToneTask(500, 150, 10));    // SD エラー: 警告ビープ（500Hz を 10 回）
  }

  draw_boot_diag(0);      // 前半ページ: SD / GNSS / MS5611 / SCH16T
  float center_lat = 35.2334225841915;
  float center_lon = 136.091056306493;

  // 起動アニメーションは自機表示なし。TRACKUP 時の get_self_cy()=180 が適用されると
  // 地図が 60px 下にずれるため、アニメーション全体を強制的に NORTHUP 基準で描画する。
  // ※ここより前で sd_setup_complete 待ちが完了しているため upward_mode は SD 読み込み済みの値。
  int saved_upward_mode = upward_mode;
  upward_mode = MODE_NORTHUP;

  draw_startup_frame(center_lat, center_lon, 2.5);


  // ★ ロゴは FLASH に持つようになった（logo_data.h）。
  //   以前は Core1 が SD の logo.bmp を読み終えるのを最大 1.9 秒待っていたが、
  //   もう待つ必要が無い。SD が読めない機体でもロゴが出るし、
  //   logo_sprite（240x52 = 24KB の RAM）も要らなくなった。
  //   ロゴはジングルのあいだ出しておき、ズームインの始まり（STARTUP_ZOOMIN_START_MS）まで待つ。
  {
    // pushImage()（pushPixels 経由）は既定で色バイトを入れ替えて送る。
    // LOGO_DATA は素の RGB565 値（旧 SD 版の drawPixel と同じ並び）なので、
    // 既定のままだと二重に入れ替わってカラフルなモザイクになる。ここだけ true にして戻す。
    tft.setSwapBytes(true);
    tft.pushImage(0, 0, LOGO_W, LOGO_H, LOGO_DATA);
    tft.setSwapBytes(false);
    backscreen.pushSprite(0, 52);  // ロゴ下の琵琶湖地図を復元
    startup_wait_until(t0, STARTUP_ZOOMIN_START_MS);
  }

  // ズームイン: 琵琶湖全体（縮尺 2.5）からプラットホーム（12.5）へ寄る。
  // 毎コマ「区間の何割まで来たか」から位置と縮尺を決めるので、描画が遅くても区間の終わりで必ず止まる。
  for (;;) {
    const float p = startup_progress(t0, STARTUP_ZOOMIN_START_MS, STARTUP_ZOOMIN_END_MS);
    draw_startup_frame(mapf(p, 0, 1, center_lat, pla_lat), mapf(p, 0, 1, center_lon, pla_lon), 2.5f + 10.0f * p);
    if (p >= 1.0f) break;   // 最後のコマは必ず p = 1（ズームアウトの出発点）を描いてから抜ける
  }

  // ★ ここでフッターを後半ページへ切り替える。アニメーションの折り返し地点で、
  //   前半（ロゴ＋ズームイン）は約 2.8 秒、後半（ズームアウト＋帰属表示）は約 4.6 秒。
  //   前半ページは SD の初期化待ちのあいだも出ているので、どちらも読む時間がある。
  draw_boot_diag(1);      // 後半ページ: E220（無線）
  startup_wait_until(t0, STARTUP_ZOOMOUT_START_MS);

  // ズームアウト: プラットホームから日本全体へ引きながら北へ流す。
  // コマ数で進めていたときの動き（40 コマ。1 コマごとに縮尺 ×0.89、中心の緯度をコマ番号 ×0.005 ずつ北へ足す）を
  // 連続な式にしたもの。k がそのときのコマ番号（0〜39）にあたる。縮尺は最後のコマで 0.118。
  const float out_lat0 = center_lat;
  for (;;) {
    const float p = startup_progress(t0, STARTUP_ZOOMOUT_START_MS, STARTUP_ZOOMOUT_END_MS);
    const float k = 39.0f * p;
    const float scale   = 12.5f * powf(0.89f, k + 1.0f);
    const float lat_end = out_lat0 + 0.005f * k * (k + 1.0f) / 2.0f;
    draw_startup_frame(mapf(k, 0, 40, pla_lat, lat_end), mapf(k, 0, 40, pla_lon, center_lon), scale);
    if (p >= 1.0f) break;
  }

  // 最後のコマ（帰属表示）を残す。ズームアウトが遅れて終わっても、ここから数える。
  startup_wait_until(millis(), STARTUP_HOLD_MS);

  upward_mode = saved_upward_mode;  // TRACKUP/NORTHUP 設定を復元
}
// デモ飛行中の通知ボックスを backscreen に描画する。
// 選択中の地点名を出すので、どの地点を表示しているか画面で分かる。
void draw_demo_biwako(){
  if((millis()/3000)%2 == 0){  // 6秒周期（3秒点灯・3秒消灯）で点滅
    backscreen.fillRect(5, 195, SCREEN_WIDTH-5*2, 15+5*2, COLOR_WHITE);
    backscreen.drawRect(5, 195, SCREEN_WIDTH-5*2, 15+5*2, COLOR_ORANGE);
    backscreen.setCursor(25,200);
    backscreen.setTextColor(COLOR_ORANGE);
    backscreen.print("DEMO: ");
    backscreen.print(get_demo_site_name(get_demo_site()));
  }
}


// リプレイモード中であることを backscreen に赤枠付きで通知する。
// draw_demo_biwako と同スタイル。画面上部に配置して常に視認できるようにする。
void draw_replay_indicator(){
  if(blink_1s()){
    backscreen.fillRect(5, 195, SCREEN_WIDTH-5*2, 20, COLOR_WHITE);
    backscreen.drawRect(5, 195, SCREEN_WIDTH-5*2, 20, COLOR_RED);
    backscreen.drawRect(6, 196, SCREEN_WIDTH-5*2-2, 18, COLOR_RED);
    backscreen.setTextColor(COLOR_RED);
    backscreen.loadFont(AA_FONT_SMALL);
    // ★ 受信ログ（received/）の再生は **自機ではなく機体の飛行**なので区別する。
    //   ファイル名の頭を見るだけで判定できるので、状態変数を増やさない。
    static const char kRxPrefix[] = REPLAY_RECEIVED_DIR "/";
    const char* fn = get_replay_filename();
    const bool rx = (strncmp(fn, kRxPrefix, sizeof(kRxPrefix) - 1) == 0);
    backscreen.setCursor(rx ? 84 : 95, 199);
    backscreen.print(rx ? "REPLAY RX" : "REPLAY");
  }
}

// 待機中の自動減光（backlight.cpp の dim_tick）の間、地図の中央に「DIM MODE」と戻し方を出す（2026-11-19）。
// 暗くなった理由が画面に無いと、故障と思われかねないため。
// ★ レイヤーは低い（航跡の直後に呼ぶ）。自機マーカー・姿勢・通知の箱はこの上に重なってよい。
//   減光中は地図を読む場面ではないので、白い箱で地図を隠してよい。
// 戻し方は dim_tick() の 4) と 1)・2) に合わせる（ボタン・動かす・照度センサーの前で手をかざす・輝度 SW を High）。
//   戻す条件を足したら、ここの一覧も直すこと。
// ★ 地図（backscreen）と地図以外の画面（TFT へ直接。draw_dim_mode_notice_tft）で同じ箱を描く（2026-11-26）。
//   g は backscreen か tft。area_w × area_h の範囲の真ん中に置く（y0 = 範囲の上端）。
//   抜けるときは AA_FONT_SMALL を読み込んだまま・文字の大きさ 1（どちらもこのファイルの約束）。
template <class G>
static void dim_mode_box(G &g, int area_w, int y0, int area_h) {
  // 動き出したら自動で消えることを 2 行目に書く（「走り出しても暗いままでは」という不安を消すため。
  //   実体は対地速度 BL_DIM_SPEED_EXIT 以上か IMU の動き。2026-11-19、ユーザー）。
  //   受信機のミラー中は、機体が動き出しても戻る（dim_tick の ①'）ことを書く（2026-11-26）。
  //   IMU が無い（IMU を載せない受信機など）ときは「叩く・動かす」では戻らない（dim_tick の ②）ので、その行を出さない（2026-12-01）。
  const char* kLines[6];
  int n = 0;
  kLines[n++] = "Wake up by:";
  kLines[n++] = link_mirror_active() ? "- Plane or boat moves (auto)" : "- Start moving (auto)";
  kLines[n++] = "- Press the button";
  if (get_imu_alive()) kLines[n++] = "- Tap or move the unit";
  kLines[n++] = "- Wave hand over sensor";
  kLines[n++] = "- Brightness SW to HIGH";
  const int title_sz = 3;                   // 内蔵フォント 6x8 の 3 倍＝18x24（日本語・大きい AA フォントは無い）
  const char* title = "DIM MODE";
  const int title_w = (int)strlen(title) * 6 * title_sz;
  const int title_h = 8 * title_sz;

  g.loadFont(AA_FONT_SMALL);
  const int fh = g.fontHeight();
  int list_w = 0;
  for (int i = 0; i < n; i++) {
    const int w = g.textWidth(kLines[i]);
    if (w > list_w) list_w = w;
  }
  const int gap = 6;
  const int box_w = max(title_w, list_w) + 16;
  const int box_h = title_h + gap + n * fh + 14;
  const int bx = (area_w - box_w) / 2;
  const int by = y0 + (area_h - box_h) / 2;
  g.fillRect(bx, by, box_w, box_h, COLOR_WHITE);
  g.drawRect(bx, by, box_w, box_h, COLOR_GRAY);

  g.unloadFont();
  g.setTextSize(title_sz);
  g.setTextColor(COLOR_BLACK, COLOR_WHITE);
  g.setCursor((area_w - title_w) / 2, by + 7);
  g.print(title);
  g.setTextSize(1);

  g.loadFont(AA_FONT_SMALL);                // フォントを戻して抜ける（このファイルの約束）
  g.setTextColor(COLOR_BLACK, COLOR_WHITE);
  const int lx = (area_w - list_w) / 2;
  int ly = by + 7 + title_h + gap;
  for (int i = 0; i < n; i++) {
    g.setCursor(lx, ly);
    g.print(kLines[i]);
    ly += fh;
  }
}

void draw_dim_mode_notice() {
  if (!backlight_is_dimmed()) return;
  dim_mode_box(backscreen, VSI_X, 0, BACKSCREEN_SIZE);   // VSI の左までが地図
}

// 地図以外の画面の DIM MODE（2026-11-26）。その画面を描いた上へ TFT に直接重ねる（GPS_TFT_map.ino の draw_current_screen）。
// ★ 画面の真ん中に置く。どの画面も本体（設定画面は y=30、ほかは y=40 から 240px）を backscreen ごと送り直すか
//   TFT を塗り直すので、戻ったあとの描き直しで箱は残らない。真ん中の箱（高さ約 140px）はその範囲に収まる。
void draw_dim_mode_notice_tft() {
  dim_mode_box(tft, SCREEN_WIDTH, 0, SCREEN_HEIGHT);
}

// backscreen スプライトを白でクリアする（毎フレームの描画前に呼ぶ）。
// VSIスプライト（5×240px）を鉛直速度に応じて描画する。
// 中心 Y=120 が 0 m/s の基準線（白）。上昇=緑バー、下降=シアンバー。
// 不感域なし。最大バー長 120px（±1.5 m/s で振り切り）。
// バーの上にグレー線（バリオ閾値 KF:±0.3 / MS5611単独:±0.6 m/s）と白線（±0.5 m/s, ±1.0 m/s）を重ねて描画。
void draw_vsi() {
    // ★ 供給元の判断は imu.cpp の vario_* に集約してある（音と同じものを見る）。
    //   ここに `get_imu_ok()` / `get_airdata_ok()` を書き戻さないこと。
    //   ミラー中は送信機の V/S をそのまま出す（自機のセンサーの有無は無関係）。
    float vspeed = vario_vspeed_mps();
    vsi_sprite.fillScreen(TFT_BLACK);
    vsi_sprite.drawFastHLine(0, 120, VSI_W, TFT_WHITE);  // 0 m/s 基準線
    if (!vario_source_ok()) return;
    const float MAX_VSPEED = 1.5f;
    const int   BAR_MAX_PX = 120;
    if (vspeed > 0) {
        // 上昇: 中心から上方向に緑バー（1.5 m/s で振り切り）
        int bar = (int)(min(vspeed, MAX_VSPEED) / MAX_VSPEED * BAR_MAX_PX);
        vsi_sprite.fillRect(0, 120 - bar, VSI_W, bar, TFT_GREEN);
    } else if (vspeed < 0) {
        // 下降: 中心から下方向にシアンバー（1.5 m/s で振り切り）
        int bar = (int)(min(-vspeed, MAX_VSPEED) / MAX_VSPEED * BAR_MAX_PX);
        vsi_sprite.fillRect(0, 121, VSI_W, bar, TFT_CYAN);
    }
    // 閾値ラインをバーの上に重ねて描画（バーがなくても常に表示）
    // グレー線: バリオ音デッドバンド閾値。**選び方ごと** vario_deadband_mps() に
    // 預けてあるので、音（sound.cpp）と線が構造的にずれない
    // （0.983 まで定数は共有していたが「どちらを選ぶか」の判定式が別々だった）。
    //   KF融合中(IMU+MS5611): ±0.20 m/s = ±16px / MS5611単独: ±0.60 m/s = ±48px
    const float db_mps = vario_deadband_mps();
    const int db_px = (int)(db_mps / MAX_VSPEED * BAR_MAX_PX + 0.5f);
    vsi_sprite.drawFastHLine(0, 120 - db_px, VSI_W, TFT_DARKGREY);
    vsi_sprite.drawFastHLine(0, 120 + db_px, VSI_W, TFT_DARKGREY);
    // 白線: ±0.5 m/s = ±40px, ±1.0 m/s = ±80px  (v/1.5*120)
    vsi_sprite.drawFastHLine(0, 120 - 40, VSI_W, TFT_WHITE);     // +0.5 m/s
    vsi_sprite.drawFastHLine(0, 120 + 40, VSI_W, TFT_WHITE);     // -0.5 m/s
    vsi_sprite.drawFastHLine(0, 120 - 80, VSI_W, TFT_WHITE);     // +1.0 m/s
    vsi_sprite.drawFastHLine(0, 120 + 80, VSI_W, TFT_WHITE);     // -1.0 m/s
}

// backscreen スプライトを TFT の (0, 50) に転送する（ヘッダー 50px の下から表示）。
// 転送前に VSI を backscreen の右端 X=VSI_X に合成する。
// ============================================================
// draw_eskf_attitude(): 地図上に姿勢を 3 行で重ねる
// ============================================================
// 背景は敷かず地図へ直接上書きする。リプレイ中は姿勢ログがある日のみ。
// 位置は左下。最下行(JST 時刻)のすぐ上を最下段とし、下から上へ
// Rtrim → R → P と積む。
// ヨー精度（Y95）は中央のヨー 3 桁（draw_eskf_yaw）の真下、風速と風の矢印は右下に置く（2026-11-17 に左下から移した）。
// 平均ピッチはヘッダー右の大きい枠へ移した（同じ情報を 2 か所に出さない）。
// DEBUG_ESKF の有無でこの位置と大きさを変えないこと。
//
//   Avg**s P : 平均ピッチ。大きい字（NM_FONT_MEDIUM）＝一番見るべき値。
//   P / R    : 瞬時値。参考なので小さい字（AA_FONT_SMALL）。
//
// ロールは BANK_WARN_DEG を超えたら赤にする（バンク超過の気付き用）。
// 左端に寄せてあるのは、TRACKUP のとき自機アイコン（cy=180）の真下に
// draw_eskf_yaw() のヨー数値が入るため、中央付近を空けておく必要があるから。
// 自動ロールトリムの累積補正量の表示色。
// 正しく取り付いていれば実測上ほぼ 0 のままなので、大きな累積は
// 「取り付けか機体に異常があり、バンク警報の基準がずれている」ことを意味する。
// 表示は 8px と小さいが、色なら周辺視野でも気づける。
static uint16_t roll_trim_color(float trim) {
  const float a = fabsf(trim);
  if (a >= ROLL_TRIM_ALERT_DEG) return COLOR_RED;
  if (a >= ROLL_TRIM_WARN_DEG)  return COLOR_ORANGE;
  return COLOR_GRAY;
}

// 姿勢の値が「ありえない」範囲か（設置ミス・較正忘れの疑い）。
// true のとき数値を灰色にして、機体の姿勢としては信用できないことを示す。
static inline bool attitude_implausible(float deg) {
  return fabsf(deg) >= ATTITUDE_IMPLAUSIBLE_DEG;
}

// 風速に応じた矢印の色。しきい値は settings.h。
static uint16_t wind_arrow_color(float mps) {
  if (mps <= WIND_COL_LOW_MAX) return COLOR_GREEN;        // 緑
  if (mps <= WIND_COL_MID_MAX) return COLOR_WIND_PURPLE;    // 紫
  return COLOR_RED;                               // 赤
}


// 風ベクトルの矢印を (cx,cy) を中心に描き、その回転中心に風向を数字で重ねる。
// 長さは固定で、強さは色で表す。
// screen_deg: 画面の上を 0 とした時計回りの角度。前方は (+sin, -cos)。
// dir_to_deg: 風の真方位（attitude_get_wind() の「吹いていく向き」をそのまま渡す）。
// 矢印は「風が吹いていく向き」を指す。**中心の数字はその逆**で、気象通報と同じ
// 「吹いてくる向き」（南西の風なら 230）。矢印と数字が 180 度逆を向くのは意図通り。
static void draw_wind_arrow(int cx, int cy, float screen_deg, uint16_t col, float dir_to_deg) {
  const float a = deg2rad(screen_deg);
  const float ca = cosf(a), sa = sinf(a);
  const int h = WIND_ARROW_LEN_PX / 2;
  const int tipx  = cx + (int)lroundf(sa * h),  tipy  = cy - (int)lroundf(ca * h);
  const int tailx = cx - (int)lroundf(sa * h),  taily = cy + (int)lroundf(ca * h);

  // 中心に置く数字。フォントと色は draw_eskf_yaw() の機首方位に合わせる
  // （並べて読むものなので、大きさや色が違うと別の意味の値に見える）。
  char buf[8];
  snprintf(buf, sizeof(buf), "%03d", ((int)lroundf(dir_to_deg + 180.0f) % 360 + 360) % 360);
  backscreen.loadFont(AA_FONT_SMALL);
  const int tw = backscreen.textWidth(buf), th = backscreen.fontHeight();

  // 矢じりの底辺の中心。先端から WIND_ARROW_HEAD_PX 手前。
  const int hw = WIND_ARROW_HEAD_PX;
  const int bx = cx + (int)lroundf(sa * (h - hw)), by = cy - (int)lroundf(ca * (h - hw));

  // 軸は数字の手前で切る。切る長さは「幅 tw・高さ th の文字箱が矢印の向きへ
  // どれだけ張り出すか」= (tw/2)|sin| + (th/2)|cos|。こうしておくと横向きの
  // 矢印でも軸が数字を突き抜けない。
  const int gap = (int)lroundf(fabsf(sa) * tw * 0.5f + fabsf(ca) * th * 0.5f) + 2;
  const int gx = (int)lroundf(sa * gap), gy = (int)lroundf(ca * gap);
  if (gap < h)      backscreen.drawWideLine(tailx, taily, cx - gx, cy + gy, WIND_ARROW_WIDTH_PX, col);
  // ★ 先端側は tip ではなく**矢じりの底辺 (bx,by) まで**。
  //   drawWideLine は端が半径 WIND_ARROW_WIDTH_PX/2 の丸（TFT_eSPI.cpp: "rounded ends"）で、
  //   tip まで引くとその丸が頂点から 2px はみ出し、**先端が三角形でなく瘤になる**
  //   （矢じりを後から描いても、はみ出した分は三角形の外なので消えない）。
  //   数字が底辺より外まで来る角度（横向き）では、そもそも描く軸が無い。
  //   残りが軸の太さに満たないときも描かない。**丸い端だけが底辺の外へ出て、
  //   矢じりが欠けたように見える**（真下向きに近い角度で目立つ）。
  if (h - hw - gap >= WIND_ARROW_WIDTH_PX)
    backscreen.drawWideLine(cx + gx, cy - gy, bx, by, WIND_ARROW_WIDTH_PX, col);

  // 矢じり。底辺の半幅は矢じり長の 0.55 倍。
  const int px = (int)lroundf(ca * hw * 0.55f), py = (int)lroundf(sa * hw * 0.55f);
  backscreen.fillTriangle(tipx, tipy, bx + px, by + py, bx - px, by - py, col);

  // 数字は軸・矢じりより後に描く（万一重なっても数字が読める側に残す）。
  backscreen.setTextColor(COLOR_BLACK);
  backscreen.setCursor(cx - tw / 2, cy - th / 2);
  backscreen.print(buf);
}

#define ESKF_LABEL_X        2
// 右下の風の矢印の右端。右端の縮尺の棒（try_draw_km_distance()。棒は x=233、
// 上端の数字と "km" は x=215 から）にかからないよう、その 3px 手前で止める。
#define WIND_BLOCK_RIGHT_X  (BACKSCREEN_SIZE - 2 - 5 - 18 - 3)
// 風速の行（"W 3.2m/s"）の右端。下段に置くと中央の Y95（右端 x≈148〜153）と重なるため、
// 縮尺の縦棒（x=233）の手前まで右へ寄せる。
#define WIND_TEXT_RIGHT_X   (BACKSCREEN_SIZE - 2 - 5)
#define ESKF_VALUE_RIGHT_X  50    // P / R の値の右端（ここへ右揃え。桁が揃う）
#define ESKF_ROW_GAP        1     // 各行の隙間 [px]
// 最下段(Rtrim, 内蔵フォント8px)の下端から最下行(JST 時刻)までの余白 [px]。
// sAcc と MaxGS を他所へ移して空いたので、ブロック全体を下へ寄せてある。
#define ESKF_BOTTOM_GAP     2

// 地上チェックの許容範囲を値の右へ赤で添える（ground_warn_shown の間だけ呼ぶ）。
// ★ 範囲が分かるのは自機のときだけ。ミラー中は電波に載っていないので色だけにする
//   （ボートの範囲を出すと、機体の判定とは別物を「機体の許容範囲」と読まれる）。
static void draw_ground_ok_range(int y, bool pitch) {
  if (link_mirror_active()) return;
  backscreen.setTextColor(COLOR_RED);
  backscreen.setCursor(ESKF_VALUE_RIGHT_X + 4, y);
  backscreen.printf("ok %+.1f..%+.1f", pitch ? ground_pitch_ok_lo : ground_roll_ok_lo,
                                       pitch ? ground_pitch_ok_hi : ground_roll_ok_hi);
}

// 中央のヨー表示（draw_eskf_yaw()、"035±3"）の行の上端。自機アイコン（尾翼の下端は cy+TRIANGLE_SIZE/2）のすぐ下。
static int eskf_yaw_row_y() {
  return get_self_cy() + TRIANGLE_SIZE / 2 + 3;
}

// 較正のやり直しの警告を描く位置（draw_eskf_attitude() が決め、push_backscreen() が描いて -1 に戻す。BUG-87）
static int  s_eskf_warn_y    = -1;
static bool s_eskf_warn_boat = false;

static uint16_t s_attitude_notice = 0;  // この地図フレームに専用の説明がある不足項目

void draw_eskf_attitude() {
  // 機能そのものが OFF なら何も出さない（ESKF 導入前と同じ見た目に戻す）。
  // ★ ミラー中は自機のスイッチを見ない（送信機の姿勢を出す。下の eskf_display_enabled() が判断する）。
  if (!link_mirror_active() && !attitude_get_rpy_enabled()) return;

  // 機能は ON なのに姿勢が出せない状態。何も描かないと「表示が壊れた」のか
  // 「まだ準備中」なのか区別できないので、理由だけ 1 行出す。
  // 屋外で GNSS 速度が入れば 0.5 秒ほどで READY になるので、通常は一瞬しか見えない。
  // IMU 非搭載機は姿勢機能自体が無いので対象外（出しっぱなしになってしまう）。
  // ★ **ミラー中は出さない。** ここで言う「準備中」は *この装置の ESKF* の話で、
  //   画面に出しているのは機体の姿勢なので関係が無い。しかも return しているため、
  //   **受信機自身の ESKF が READY になるまでミラーした姿勢ブロックが丸ごと
  //   出なくなる**（P / R / Y95 / 風 / Rtrim の全部）。
  // ※ デモ中も姿勢（ロール・ピッチ）は実機 IMU 値を使用する仕様のため、未収束時の "ESKF Not ready" 表示は意図通り。
  if (!getReplayMode() && !link_mirror_active() && get_imu_ok() && !attitude_ready()) {
    backscreen.setTextWrap(false);
    backscreen.loadFont(AA_FONT_SMALL);
    const int fh = backscreen.fontHeight();
    const int y2 = BACKSCREEN_SIZE - 9 - 8 - ESKF_BOTTOM_GAP;
    float rem = (ESKF_STATIC_INIT_US * 1e-6f) - attitude_get_static_secs();
    if (rem < 0.0f) rem = 0.0f;
    backscreen.setTextColor(COLOR_ORANGE);
    backscreen.setCursor(ESKF_LABEL_X, y2 - fh - ESKF_ROW_GAP);
    s_attitude_notice |= RDY_ESKF;
    backscreen.print("ESKF Not ready");
    backscreen.unloadFont();
    backscreen.setTextSize(1);
    backscreen.setCursor(ESKF_LABEL_X, y2);
    backscreen.printf("Hold still %.1fs", rem);
    backscreen.loadFont(AA_FONT_SMALL);
    backscreen.setTextColor(COLOR_BLACK);
    return;
  }

  if (!eskf_display_enabled()) return;  // リプレイで姿勢ログが無い日

  float r, p, y = 0.0f;
  if (link_mirror_active()) {
    if (!link_get_attitude(r, p)) return;    // 受信データに姿勢が載っていない
  } else if (getReplayMode()) {
    if (!get_replay_attitude(r, p)) return;  // その日の姿勢ログが無い
  } else {
    attitude_get_euler(r, p, y);
  }

  char rbuf[8], pbuf[8];
  snprintf(rbuf, sizeof(rbuf), "%+5.1f", r);
  snprintf(pbuf, sizeof(pbuf), "%+5.1f", p);

  // 平均ピッチだけを NM_FONT_MEDIUM の大きい字にする。
  // 瞬時ピッチは周期 2〜6.7 秒の振動が主で std 1.23 度あり操縦の指標にならない。
  // 平均なら std 0.37 度まで落ちて 1 度の変化が有意に読める（窓長は PITCH_AVG_SEC）。
  // 瞬時の P / R は参考値なので AA_FONT_SMALL に落とす。
  // リプレイでは実機（机の上）の平均ではなく、記録された当時の値を出す。
  backscreen.setTextWrap(false);
  backscreen.loadFont(AA_FONT_SMALL);
  const int fh_s = backscreen.fontHeight();

  // 下から積む。最下段は Rtrim（内蔵フォント 8px）で、その下は JST 時刻の行。
  const int yrtrim = BACKSCREEN_SIZE - 9 - 8 - ESKF_BOTTOM_GAP;
  const int yroll  = yrtrim - fh_s - ESKF_ROW_GAP;                 // ロール
  const int ypit   = yroll  - fh_s - ESKF_ROW_GAP;                 // ピッチ
  const int ypavg  = ypit - fh_s - ESKF_ROW_GAP;
  float pavg;
  const bool have_pavg = ias_pitch_avg(pavg);

  // ---- 風ベクトル（右下）----
  // 風は「対気速度の向き＝機首方位」を前提にするので、ヨーが著しく信頼できて、かつ
  // 直進が累計 WIND_LPF_SEC 秒たまるまで出ない。
  // リプレイでは記録された値をそのまま出す。
  {
    float wspd = 0.0f, wdir = 0.0f;
    bool  has_wind;
    // ★ **ヨー信頼性のゲートは 3 経路すべてに掛けること。**
    //   風は「対気速度の向き＝機首方位」を前提にしているので、ヨーが信用できない区間の
    //   値は原理的に当てにならない。以前はこのゲートが自機の経路にしか無く、
    //   **機体の画面が隠している風をボートの画面が出していた**（ミラー中）。
    //   リプレイも同じで、「その時に画面へ出ていた値を再現する」という
    //   リプレイの建て付けと食い違っていた。
    //   判定に使う yaw_acc95 は SD ログにもダウンリンクにも入っているので
    //   （eskf_display_yaw_acc() が 3 系統とも面倒を見る）、どの経路でも
    //   **当時と同じ条件を復元できる**。記録・送信そのものは止めない（後から解析したいため）。
    if (is_demo_active()) {
      // デモは表示確認用。実機の推定条件（直進 10 秒など）を待たずに矢印を出す。
      has_wind = attitude_get_wind_enabled() && demo_wind(wspd, wdir);
    } else if (!eskf_yaw_high_confidence()) {
      has_wind = false;                        // ヨーが信用できない ＝ 風も信用できない
    } else if (link_mirror_active()) {
      has_wind = link_get_wind(wspd, wdir);
    } else if (getReplayMode()) {
      has_wind = get_replay_wind(wspd, wdir);
    } else {
      has_wind = attitude_get_wind_enabled() && attitude_get_wind(wspd, wdir);
    }

    // 左下のブロック（P / R / Rtrim）の上端。較正のやり直しの警告はこの上に出す。
    const int yblock_top = have_pavg ? ypavg : ypit;
    if (has_wind) {
      // 数値だけ NM_FONT_MEDIUM。Arial_Black22 は数字と +-. しか持たないので、
      // "W" と "m/s" は AA_FONT_SMALL のまま描いて数字だけ大きくする。
      char nbuf[8];
      snprintf(nbuf, sizeof(nbuf), "%.1f", wspd);
      const int wlw = backscreen.textWidth("W");
      const int uw  = backscreen.textWidth("m/s");
      backscreen.loadFont(NM_FONT_MEDIUM);
      const int fh_m = backscreen.fontHeight();
      const int nw   = backscreen.textWidth(nbuf);

      // 右下に上段「矢印」・下段「風速の行（W 3.2m/s）」を縦に積む。
      // 下端は最下行（JST 時刻・MaxGS）の上。
      // ★ 風速の行は TRACKUP で中央の Y95 と同じ高さになるため、右端を WIND_TEXT_RIGHT_X まで
      //   右へ寄せて重なりを避ける。矢印は縮尺の数字と "km"（x=215〜）を避けるため従来の右端（WIND_BLOCK_RIGHT_X）のまま。
      const int wbot      = BACKSCREEN_SIZE - 9 - ESKF_BOTTOM_GAP;
      const int wtext_w   = wlw + 3 + nw + 2 + uw;
      const int wtext_x   = WIND_TEXT_RIGHT_X - wtext_w;
      const int ywtxt     = wbot - fh_m;
      const int arrow_top = ywtxt - ESKF_ROW_GAP - WIND_ARROW_LEN_PX;
      const int ylbl  = ywtxt + (fh_m - fh_s) / 2;   // 小文字は数値の高さの中央へ
      backscreen.setTextColor(COLOR_BLACK);
      backscreen.setCursor(wtext_x + wlw + 3, ywtxt);
      backscreen.print(nbuf);
      backscreen.loadFont(AA_FONT_SMALL);
      backscreen.setCursor(wtext_x, ylbl);
      backscreen.print("W");
      backscreen.setCursor(wtext_x + wlw + 3 + nw + 2, ylbl);
      backscreen.print("m/s");

      // ★ GNSS 速度の裏付けが切れている間は、**矢印を灰色にして風のブロック全体に × を重ねる。**
      //   風は対気速度と対地速度の差から出しているので、対地速度が更新されなければ
      //   原理的に推定できない（値は最後に推定できたときのまま止まっている）。
      //   以前は数字に細い取り消し線を引くだけで、色の付いた矢印はそのまま出ていたため、
      //   **GNSS を失っている間の風を正しいと信じてしまった**（実機。トンネルの出入りで踏んだ）。
      //   値と向きを消さずに × を重ねるのは、参考情報としては読めるようにするため
      //   （strike_through と同じ考え方。色も P / R の取り消し線とそろえた）。
      const bool wstale = eskf_display_gnss_stale();

      // 矢印は地図と同じ向き合わせ（TRACKUP は画面上＝トラック、NORTHUP は北）
      const float wscreen = is_trackupmode()
                            ? (wdir - (float)get_gnss_truetrack()) : wdir;
      // 中心の数字は真方位なので、地図の向き（wscreen）とは別に wdir をそのまま渡す。
      const int acx = WIND_BLOCK_RIGHT_X - WIND_ARROW_LEN_PX / 2 - 2;
      const int acy = arrow_top + WIND_ARROW_LEN_PX / 2;
      draw_wind_arrow(acx, acy, wscreen, wstale ? COLOR_GRAY : wind_arrow_color(wspd), wdir);

      // × は矢印の数字より後に描く（上に重ねる）。範囲は風のブロック全体（矢印と風速の行）。
      if (wstale) {
        const int ax_l = acx - WIND_ARROW_LEN_PX / 2;
        const int x0 = (ax_l < wtext_x) ? ax_l : wtext_x, x1 = WIND_TEXT_RIGHT_X;
        const int y0 = arrow_top;
        const int y1 = ywtxt + fh_m;
        backscreen.drawWideLine(x0, y0, x1, y1, WIND_STALE_CROSS_PX, COLOR_ORANGE);
        backscreen.drawWideLine(x1, y0, x0, y1, WIND_STALE_CROSS_PX, COLOR_ORANGE);
      }
    }

    // ---- 較正のやり直しが必要（マウントから外された形跡がある）----
    // この状態では表示している姿勢そのものが信用できないので、設定画面まで
    // 行かないと分からないのでは遅い。地図上でも赤字で出す。
    // ★ 判定は eskf_display_needs_apply()（供給元 3 系統を見る）。リプレイ中は
    //   出さず、ミラー中は**送信機の**状態を出す。ここに attitude_needs_apply() を
    //   直接書かないこと。出している姿勢と警告の対象が食い違う。
    // ★ 点滅させる（3 秒のうち 1 秒だけ出す）。
    //   対処できるのは地上だけなので、音は地上でしか鳴らさない（.ino 参照）。
    //   そのぶん、万一この状態で飛んでしまったときに地図を隠し続けないよう、
    //   表示のほうは消えている時間を長めに取る。
    // ★ 自機の状態を出しているときは、下に「ボートなら ESKF を切る」を添える。
    //   ボートに積んだ PONS は揺れでマウントから外れたと判定されやすいが、ボートでは
    //   自機の姿勢を使わないので、較正ではなく ESKF（IMU/ESKF 画面の Roll/Pitch/Yaw func）を
    //   OFF にすれば済む。この 1 行だけだと「較正しなければならない」と勘違いされていた。
    //   ミラー中は添えない。このときの警告は**機体の**状態で、機体は較正するのが正しい
    //   （ボートの ESKF を切っても消えない）。
    if (eskf_display_needs_apply() && (millis() / 1000) % 3 == 0) {
      const bool boat_hint = !link_mirror_active();
      int yw = yblock_top - ESKF_ROW_GAP - fh_s;
      if (boat_hint) yw -= fh_s + ESKF_ROW_GAP;
      // ★ ここでは描かず、位置だけ覚えて push_backscreen() の無線のアイコンより後に描く（2026-11-13、BUG-87）。
      //   当時は風の矢印が左下の P の上に積まれていて、この 2 行が y≈44〜77 に来て、地図の左上にあった
      //   無線のアイコン（x=3〜56, y=40〜76。後から描く）と重なり、赤い字が橙・緑の絵に潰されていた。
      //   2026-11-17 に無線のアイコンは右上へ、風は右下へ移したが、描く順はこのまま。
      s_eskf_warn_y    = yw;
      s_eskf_warn_boat = boat_hint;
    }
  }

  // ---- 中段: P ----
  // 飛行中のピッチは色を変えない。ピッチ単独では失速余裕を判定できないため
  // （本来は迎角が要る。実測でも 平均ピッチと対気速度の相関は -0.14 と弱く、
  //   迎角推定も対地経路角の 平均がほぼゼロで補正にならなかった）。
  // 赤にするのは地上チェックが鳴っている間だけ（ground_warn_shown）。許容範囲も添える。
  const bool gpitch = ground_warn_shown(true);
  backscreen.setTextColor(COLOR_GRAY);
  backscreen.setCursor(ESKF_LABEL_X, ypit);
  backscreen.print("P");
  backscreen.setTextColor(attitude_implausible(p) ? COLOR_GRAY
                          : (gpitch ? COLOR_RED : COLOR_BLACK));
  backscreen.setCursor(ESKF_VALUE_RIGHT_X - backscreen.textWidth(pbuf), ypit);
  backscreen.print(pbuf);
  if (gpitch) draw_ground_ok_range(ypit, true);
  // ★ GNSS 速度が止まると**ロール・ピッチの錨が無くなる**（比力から遠心力と
  //   加減速分を差し引けないので、旋回中はロールを過小評価し加減速中はピッチがずれる。
  //   それを直すのが GNSS 速度援用の ESKF そのもの）。値は残して線だけ引く。
  // 向き待ち（YAW ALIGN）は黄色の線（GNSS は来ていて、動き出せば数秒で直る。故障の橙と分ける）
  const EskfGnssState gst = eskf_display_gnss_state();
  if (have_pavg) {
    char avg_buf[12];
    snprintf(avg_buf, sizeof(avg_buf), "%+.1f", pavg);
    const int value_x = ESKF_LABEL_X + draw_average_pitch_label(ESKF_LABEL_X, ypavg, COLOR_GRAY) + 4;
    backscreen.setTextColor(attitude_implausible(pavg) ? COLOR_GRAY : (gpitch ? COLOR_RED : COLOR_BLACK));
    backscreen.setCursor(value_x, ypavg);
    backscreen.print(avg_buf);
    if (gst != EGS_OK)
      strike_through(backscreen, ESKF_LABEL_X, ypavg + fh_s / 2,
                     value_x + backscreen.textWidth(avg_buf) - ESKF_LABEL_X,
                     gst == EGS_YAW_ALIGN ? COLOR_YELLOW : COLOR_ORANGE);
  }
  if (gst != EGS_OK)
    strike_through(backscreen, ESKF_LABEL_X, ypit + fh_s / 2,
                   ESKF_VALUE_RIGHT_X - ESKF_LABEL_X, gst == EGS_YAW_ALIGN ? COLOR_YELLOW : COLOR_ORANGE);

  // ---- 最下段: R ----
  backscreen.setTextColor(COLOR_GRAY);
  backscreen.setCursor(ESKF_LABEL_X, yroll);
  backscreen.print("R");
  // ありえない値なら灰色（設置ミスの疑い）。それ以外はバンク超過と、地上チェックが
  // 鳴っている間だけ赤（地上チェックのしきい値 3 度はバンク警告の 4 度より小さいので、
  // 3〜4 度では以前は黒のままだった）。地図の上に直接描くので通常色は黒（フッターと同じ）。
  const bool groll = ground_warn_shown(false);
  backscreen.setTextColor(attitude_implausible(r) ? COLOR_GRAY
                          : ((fabsf(r) > BANK_WARN_DEG || groll) ? COLOR_RED : COLOR_BLACK));
  backscreen.setCursor(ESKF_VALUE_RIGHT_X - backscreen.textWidth(rbuf), yroll);
  backscreen.print(rbuf);
  if (groll) draw_ground_ok_range(yroll, false);
  if (gst != EGS_OK)      // P 行と同じ理由・同じ色
    strike_through(backscreen, ESKF_LABEL_X, yroll + fh_s / 2,
                   ESKF_VALUE_RIGHT_X - ESKF_LABEL_X, gst == EGS_YAW_ALIGN ? COLOR_YELLOW : COLOR_ORANGE);
  backscreen.setTextColor(COLOR_BLACK);

  // ---- R の下: 自動ロールトリムの累積補正量（内蔵フォント 8px = 最小）----
  // どれだけ自動補正が入っているかを飛行中にも確認できるようにする。
  // リプレイでは記録された当時の値を出す（旧 euler 形式には無いので非表示）。
  float trim_val = 0.0f;
  bool  show_trim;
  if (link_mirror_active())    show_trim = link_get_roll_trim(trim_val);
  else if (getReplayMode())    show_trim = get_replay_roll_trim(trim_val);
  else { show_trim = true; trim_val = attitude_get_roll_trim_deg(); }
  if (show_trim) {
    backscreen.unloadFont();
    backscreen.setTextSize(1);
    backscreen.setTextColor(roll_trim_color(trim_val));
    backscreen.setCursor(ESKF_LABEL_X, yrtrim);
    backscreen.printf("Rtrim%+.2f", trim_val);
    backscreen.setTextColor(COLOR_BLACK);
  }

  // この後に描く コース警告 / [GS] [m/s] [MT] と同じフォントで抜けること。
  backscreen.loadFont(AA_FONT_SMALL);
}


// ============================================================
// draw_eskf_yaw(): 自機アイコンのすぐ下に ESKF のヨー角と 95% 精度（"035±3"）を描く
// ============================================================
// フォントは [GS] [m/s] [MT] と同じ AA_FONT_SMALL。
// 方位 3 桁の色で信頼度を表す:
//   黒     = 信頼できる（95%値 < ESKF_YAW_TRUST_95_DEG）。このときアイコンも機首方向へ回る。
//   グレー = 信頼できない。アイコンは回らず対地進路（トラック）向きのまま。
// ロール・ピッチ行より後に呼ぶこと（TRACKUP では真下がその行に近いため）。
void draw_eskf_yaw() {
  if (!eskf_display_enabled()) return;

  // 旧 euler 形式のヨーは BNO085 由来で、実測で真方位から -30〜-65 度ずれていた。
  // 当時これを機首方位として表示していないので、リプレイでも再現しない
  // （eskf_display_yaw() が新形式のときだけ true を返す）。
  float y;
  if (!eskf_display_yaw(y)) return;

  char buf[8];
  snprintf(buf, sizeof(buf), "%03d", ((int)lroundf(y) % 360 + 360) % 360);

  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextWrap(false);
  const int yrow = eskf_yaw_row_y();
  const int fh   = backscreen.fontHeight();

  // 「035±3」「035±30」の形で 1 行に並べる。後ろの精度の桁数が変わっても方位 3 桁が
  // 左右に揺れないよう、左端 x0 を固定した左揃えにする（"035±3" 幅 44px がほぼ中央に来る位置）。
  const int YAW_3DIGIT_W = 27;   // NotoSansBold15 の数字送り 9px × 3 桁（末尾が '1' でも ± の位置を揺らさない）
  const int PM_GAP_L     = 1;
  const int PM_W         = 6;    // ± 記号の幅 [px]
  const int PM_GAP_R     = 1;
  const int x0           = BACKSCREEN_SIZE / 2 - 22;   // = 98

  backscreen.setTextColor(eskf_yaw_reliable() ? COLOR_BLACK : COLOR_GRAY);
  backscreen.setCursor(x0, yrow);
  backscreen.print(buf);

  float acc95 = 0.0f;
  if (eskf_display_yaw_acc(acc95)) {
    char abuf[8];
    snprintf(abuf, sizeof(abuf), "%.0f", acc95);
    const int x_pm  = x0 + YAW_3DIGIT_W + PM_GAP_L;
    const int x_acc = x_pm + PM_W + PM_GAP_R;
    const int aw    = backscreen.textWidth(abuf);
    // 向き待ち（YAW ALIGN）の間は黄色の地で強調する（ヘッダーの札・P / R の線と同じ色。2026-11-13）
    const bool aligning = (eskf_display_gnss_state() == EGS_YAW_ALIGN);
    const uint16_t acol = aligning ? COLOR_BLACK : COLOR_GRAY;
    if (aligning) {
      backscreen.fillRect(x_pm - 1, yrow - 1, (x_acc + aw) - x_pm + 2, fh + 1, COLOR_YELLOW);
    }
    // ± はフォント（NotoSansBold15）に無いので線（太さ 2px）で描く。
    // 数字の高さ（yrow+1 .. yrow+12）の中に、上段 '+'（6×6px）・隙間 2px・下段 '-'（6×2px）を収める。
    backscreen.fillRect(x_pm,     yrow + 4,  PM_W, 2, acol);   // '+' の横棒
    backscreen.fillRect(x_pm + 2, yrow + 2,  2,    6, acol);   // '+' の縦棒
    backscreen.fillRect(x_pm,     yrow + 10, PM_W, 2, acol);   // '-' の横棒
    backscreen.setTextColor(acol);
    backscreen.setCursor(x_acc, yrow);
    backscreen.print(abuf);
  }
  backscreen.setTextColor(COLOR_BLACK);
}


#ifdef DEBUG_ESKF
// ============================================================
// draw_eskf_debug(): 比較用の詳細表示（DEBUG_ESKF 有効時のみ）
// ============================================================
// 姿勢推定を実機で確かめるための評価用。地図上部に被せる。
// draw_eskf_attitude() が使う左下の領域には触れないこと。
// ヨーは σ（推定標準偏差）で信頼度を示す。水平加速度が無いと可観測にならず育つ。
void draw_eskf_debug() {
  const int x = 0, y = 2, w = 240, h = 46;

  backscreen.unloadFont();
  backscreen.fillRect(x, y, w, h, COLOR_BLACK);
  backscreen.drawRect(x, y, w, h, COLOR_GRAY);

  if (!attitude_ready()) {
    backscreen.setTextSize(2);
    backscreen.setTextColor(COLOR_YELLOW, COLOR_BLACK);
    backscreen.setCursor(x + 6, y + 6);
    backscreen.print("ESKF INIT...");
    backscreen.setTextSize(1);
    backscreen.setTextColor(COLOR_BRIGHTGRAY, COLOR_BLACK);
    backscreen.setCursor(x + 6, y + 28);
    backscreen.printf("static %.1fs / need %.1fs  %s",
                      attitude_get_static_secs(),
                      ESKF_STATIC_INIT_US / 1000000.0f,
                      attitude_is_static() ? "hold still" : "waiting");
    backscreen.loadFont(AA_FONT_SMALL);  // 内蔵フォントのまま抜けない
    return;
  }

  float er, ep, ey;  attitude_get_euler(er, ep, ey);
  float yacc = attitude_get_yaw_acc95_deg();   // 95%(2σ) 表記

  // 見出し
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_GRAY, COLOR_BLACK);
  backscreen.setCursor(x + 44,  y + 2); backscreen.print("ROLL");
  backscreen.setCursor(x + 110, y + 2); backscreen.print("PITCH");
  backscreen.setCursor(x + 182, y + 2); backscreen.print("YAW");

  // ESKF（ヨーだけ信頼度で色を変える。ロール・ピッチと同確度だと誤解させないため）
  backscreen.setTextColor(COLOR_CYAN, COLOR_BLACK);
  backscreen.setCursor(x + 2, y + 14); backscreen.print("ESKF");
  backscreen.setTextSize(2);
  backscreen.setTextColor(COLOR_WHITE, COLOR_BLACK);
  backscreen.setCursor(x + 36,  y + 12); backscreen.printf("%+5.1f", er);
  backscreen.setCursor(x + 108, y + 12); backscreen.printf("%+5.1f", ep);
  backscreen.setTextColor(yacc < 10.0f ? COLOR_WHITE
                        : yacc < 40.0f ? COLOR_YELLOW : COLOR_GRAY, COLOR_BLACK);
  backscreen.setCursor(x + 186, y + 12); backscreen.printf("%4.0f", ey);

  // ヨーの収束状態: 数値は 95%(2σ) の精度 [度]
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_GRAY, COLOR_BLACK);
  backscreen.setCursor(x + 142, y + 32);
  // ヨーの情報源。'G' = GNSS 航跡から入れた / '-' = まだ入っていない（絶対方位は無意味）
  backscreen.printf("%c%3.0f",
                    (attitude_get_yaw_source() == ATT_YAW_SRC_GNSS) ? 'G' : '-', yacc);

  backscreen.setTextSize(1);
  // 内蔵フォントのまま抜けると以降の描画が崩れるので必ず戻す（draw_eskf_attitude と同様）
  backscreen.loadFont(AA_FONT_SMALL);
}
#endif // DEBUG_ESKF


// ============================================================
// IMU / 姿勢 ESKF 画面（2 ページ構成）
// ============================================================
// ページ1: 姿勢と、機体ゼロ点の較正操作。姿勢機能のスイッチ（マスター・自動ロールトリム・風推定）もここ
// ページ2: センサーの生値・ESKF の内部状態（診断用。見るだけ）
//
// 操作: 短押し = カーソル移動 / 長押し = 実行（Exit 項目で設定画面へ戻る）
// 他の設定画面と同じ操作系に揃えてある。
extern int imu_cursor;   // GPS_TFT_map.ino で定義。ページ1のカーソル位置


// 状態マーク（設定画面の各行・各画面の右上・設定画面のフッター）。形は色から決める:
//   緑 = 丸（OK）/ 青 = 丸（充電中。電池のマークだけが使う）/ 赤 = ×（NG）/
//   グレー = ハイフン（対象外・OFF）/ それ以外（オレンジ・マゼンタなど）= 三角（途中・注意）
// ★ 色だけでは見分けにくいので形でも分ける。細い枠線だけの形は小さいと見えないので、塗りか太線で描くこと。
// ★ 判定は今までどおり「色を返す関数」（imu_status_color()・iconColor() など）の 1 か所。ここで条件を足さない。
// r は丸の半径。×・三角・ハイフンも同じくらいの大きさに見えるように合わせてある。
void draw_status_mark(TFT_eSprite &spr, int cx, int cy, int r, uint16_t col) {
  if (col == COLOR_RED) {
    const float a = r - 0.5f;                        // 中心から × の端まで
    const float w = (r >= 5) ? 0.6f * r : 2.5f;      // 線の太さ（r=4 で 2.5px、5 で 3px、6 で 3.6px）
    spr.drawWideLine(cx - a, cy - a, cx + a, cy + a, w, col);
    spr.drawWideLine(cx + a, cy - a, cx - a, cy + a, w, col);
  } else if (col == COLOR_GREEN || col == COLOR_BLUE) {
    spr.fillCircle(cx, cy, r, col);
  } else if (col == COLOR_GRAY) {
    spr.fillRect(cx - r, cy - 1, 2 * r + 1, 3, col);  // 太さ 3px のハイフン
  } else {
    // 頂点を上にした塗りの三角。丸より細く見えるので、外接の箱を 1px ずつ広げてある。
    spr.fillTriangle(cx, cy - r - 1, cx - r - 1, cy + r, cx + r + 1, cy + r, col);
  }
}

// タイトル右端の状態マークが緑（丸）になる条件を 1 か所にまとめる。
// 各メニュー行のマークもここを参照するので、条件と表示が食い違わない。
//   緑になるのは次の 5 つを全て満たすとき（どれもページ1で見える）:
//     1. ESKF が収束している（READY）        … ページ1の ESKF 行 / ページ2の READY 行
//     2. Roll/Pitch/Yaw func が ON          … ページ1
//     3. Roll trim during flight が ON      … ページ1
//     4. Wind estimate が ON                … ページ1
//     5. 自動トリムの累積が ROLL_TRIM_WARN_DEG 未満  … ページ1の Rtrim 表示
// 1 は「まだ姿勢が出せていない」状態なので、これを緑にすると準備完了と誤解する。
// 5 は、累積が大きい＝取り付けがずれていてバンク警報の基準が信用できない状態だから。
// 飛行前点検で気づけるようにする。
static bool imu_ok_ready() { return attitude_ready(); }
static bool imu_ok_rpy()   { return attitude_get_rpy_enabled(); }
static bool imu_ok_trim()  { return attitude_get_roll_trim_enabled(); }
static bool imu_ok_wind()  { return attitude_get_wind_enabled(); }
static bool imu_ok_rtrim() { return fabsf(attitude_get_roll_trim_deg()) < ROLL_TRIM_WARN_DEG; }

// メニュー行の右端に状態マークを描く（行の縦中央）。x は全行で揃える。
static void draw_imu_row_dot(int y, uint16_t col) {
  draw_status_mark(backscreen, 232, y + 7, 4, col);
}
static uint16_t imu_row_col(bool ok) { return ok ? COLOR_GREEN : COLOR_ORANGE; }

// IMU / ESKF の状態の色。この画面の右上の丸と、設定画面の IMU 行の丸（src/button.cpp）が両方これを見る。
// ★ 条件を呼び出し側に書き写さないこと。2026-11-05 まで設定画面の行は 1（READY）を見ておらず、
//   コメントでは「右上と同じ意味」なのに ESKF が収束する前から緑になっていた。
uint16_t imu_status_color() {
  // IMU が見つからない・黙った。★ v7.1 は SCH16T を必ずつなぐので赤（readiness.cpp の RDY_IMU と同じ考え）。
  //   1.04 までは「非搭載機」として灰色にしていたが、get_imu_ok() は通信が 1 秒途絶えると false に
  //   変わるので、黙った IMU まで灰色（＝対象外）に見えていた。
  if (!get_imu_alive()) return COLOR_RED;
  // マウントから外されたあと APPLY していない＝較正が無効。これだけは赤にする。
  // 姿勢の基準そのものが失われている状態で、他の設定の良し悪しより深刻なため。
  if (attitude_needs_apply() && attitude_get_rpy_enabled()) return COLOR_RED;
  const bool ok = imu_ok_ready() && imu_ok_rpy() && imu_ok_trim() && imu_ok_wind() && imu_ok_rtrim();
  return ok ? COLOR_GREEN : COLOR_ORANGE;
}

static void draw_imu_status_dot() {
  draw_status_mark(header_footer, 228, 18, 6, imu_status_color());
}

// 意図して直さない（2026-11-14 の監査）: 下端（y=280〜）は消さない（page2 も）。入口の案内 draw_imu_guide() が全面を描いてから来る
static void draw_imu_page1() {
  header_footer.fillScreen(COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 11);
  header_footer.print("IMU / ESKF  1/2");
  draw_imu_status_dot();
  header_footer.pushSprite(0, -10);

  backscreen.fillScreen(COLOR_WHITE);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextWrap(false);   // 長い項目名が 2 行に折り返さないように

  int y = 2;
  const int lh = 12;
  bool ready = attitude_ready();

  // ---- 姿勢 ----
  // ★ **列は固定 x から描く。** AA_FONT_SMALL はプロポーショナルなので、
  //   空白で詰めても桁は揃わない。
  const int cx_r = 56, cx_p = 112, cx_y = 168;   // ロール / ピッチ / ヨーの左端
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(cx_r, y);  backscreen.print("ROLL");
  backscreen.setCursor(cx_p, y);  backscreen.print("PITCH");
  backscreen.setCursor(cx_y, y);  backscreen.print("YAW");
  y += lh;
  float er, ep, ey;
  attitude_get_euler(er, ep, ey);
  backscreen.setTextColor(COLOR_BLUE, COLOR_WHITE);
  backscreen.setCursor(2, y); backscreen.print("ESKF");
  // 未初期化・IMU 途絶時は数値を出さない（単位クォータニオンのままだと
  // pitch=-90 というもっともらしい値が出て有効値と誤読される）
  if (ready) {
    backscreen.setCursor(cx_r, y); backscreen.printf("%+6.1f", er);
    backscreen.setCursor(cx_p, y); backscreen.printf("%+6.1f", ep);
    backscreen.setCursor(cx_y, y); backscreen.printf("%6.1f", ey);
  } else {
    backscreen.setCursor(cx_r, y); backscreen.print("  ---");
    backscreen.setCursor(cx_p, y); backscreen.print("  ---");
    backscreen.setCursor(cx_y, y); backscreen.print("  ---");
  }
  draw_imu_row_dot(y - 2, imu_row_col(imu_ok_ready()));
  y += lh;
  // 巡航のトリム状態は瞬時ピッチではなく 平均で見る（瞬時値は std 1.23 度の振動があるため）。
  // 直進中のロール自動トリムの累積量も併記して、どれだけ補正が入ったか分かるようにする。
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  const int pitch_label_width = draw_average_pitch_label(2, y, COLOR_GRAY);
  backscreen.setCursor(2 + pitch_label_width, y);
  if (attitude_pitch_avg_valid())
    backscreen.printf(" %.0fs %+5.1f  ", PITCH_AVG_SEC, attitude_get_pitch_avg_deg());
  else
    backscreen.printf(" %.0fs   --    ", PITCH_AVG_SEC);
  // Rtrim は緑条件の 3 つ目。しきい値を超えていることが分かるよう色を変える。
  backscreen.setTextColor(imu_ok_rtrim() ? COLOR_GRAY : COLOR_ORANGE, COLOR_WHITE);
  backscreen.printf("Rtrim %+.2f", attitude_get_roll_trim_deg());
  draw_imu_row_dot(y - 2, imu_row_col(imu_ok_rtrim()));
  y += lh + 6;

  // ---- 注意書き ----
  // 色で意味を分ける。赤は「異常＝対処が要る」、青は「操作前に確認すること」。
  // Note: 〜 を赤にしていたが、エラーが起きているように見えるので青にした。
  backscreen.setCursor(2, y);
  if (attitude_needs_apply() && attitude_get_rpy_enabled()) {
    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
    // マウントから外された形跡がある。較正をやり直すまで姿勢は信用できない。
    backscreen.print("!! REMOVED FROM MOUNT"); y += lh;
    backscreen.setCursor(2, y);
    backscreen.print("   APPLY required"); y += lh + 3;
  } else if (attitude_get_rpy_enabled() && !getReplayMode() &&
             attitude_calib_date_stale(get_gnss_jst_yyyymmdd())) {
    // 較正した日と今日（JST）が違う。電源が切れている間に外して付け直していても
    // OFF MOUNT 判定は働かないので、日付だけを手がかりに注意を促す。
    // ★ 赤にしない。付けっぱなしで日をまたいだだけのことも十分あり、
    //   その場合は較正は正しい。断定しない色（オレンジ）で出す。
    //   発報（音）は .ino 側で地上のとき一度だけ。ここは表示のみ。
    // ★ リプレイ中は出さない。リプレイ中の ubx_* は再生している CSV の日付に
    //   なるので、そのまま比べると必ず「日付が違う」になってしまう
    //   （音のほうは、外側の地上判定に !getReplayMode() が入っているので届かない）。
    const uint32_t cd = attitude_get_calib_date();
    backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    backscreen.printf("! CALIB IS FROM %02u/%02u",
                      (unsigned)(cd / 100 % 100), (unsigned)(cd % 100)); y += lh;
    backscreen.setCursor(2, y);
    backscreen.print("  APPLY again if remounted"); y += lh + 3;
  }
  // ★ 2026-11-07 まで、どちらにも当たらないときは青の注意書き
  //   「Note: Make sure actual aircraft attitude matches SET attitude」を 2 行出していた。
  //   入口の案内（画像 3 枚）が同じことを言うようになったので削り、空いた行に
  //   ヘッダー表示の選択を足した（docs/pons_tas.md §4.1）。
  const bool warn_shown = (y > 50);   // 上の赤・橙の 2 行を出したか（出していなければ y はまだ 44）

  // ---- 操作メニュー ----
  // 項目数 10。その下に stored offset と、それを APPLY した日時の 2 行（2026-11-27〜）。最終行（日時）は y≈224 までに収める
  // （backscreen は 240px。この字の高さで y≈224 が下端）。
  //   警告の 2 行が無いとき: 44 から行間 16 → 204、+4 で stored offset 208、+12 で日時 220。
  //   警告の 2 行を出しているとき: 警告の下を +3、行間を 14 に詰め、stored offset の前を +1 にする →
  //   71 から 211、stored offset 212、日時 224（日時の行を足す前は行間 15・最終行 224 だった）。
  // 項目や行を足すときはこの計算もやり直すこと。
  const int mh = warn_shown ? 14 : 16;
  bool on_ground = eskf_calib_allowed();
  for (int i = 0; i < IMU_MENU_COUNT; i++) {
    bool sel = (imu_cursor == i);
    backscreen.setCursor(2, y);
    backscreen.setTextColor(sel ? COLOR_MAGENTA : COLOR_BLACK, COLOR_WHITE);
    backscreen.print(sel ? ">" : " ");
    backscreen.setCursor(14, y);
    switch (i) {
      case IMU_MENU_SETPITCH:
        backscreen.printf("SET PITCH = %+.1f deg", attitude_get_pitch_target());
        break;
      case IMU_MENU_SETROLL:
        // 通常は 0。0 以外は「傾けたまま較正する」宣言なので目立たせる。
        // 0 以外は「傾けたまま較正する」宣言なので、カーソル位置でなくても目立たせる
        if (!sel && attitude_get_roll_target() != 0.0f)
          backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
        backscreen.printf("SET ROLL  = %+.1f deg", attitude_get_roll_target());
        break;
      case IMU_MENU_APPLY:
        // 実行可否をそのまま出す。飛行中は通さない。
        if (attitude_calib_pending())
                             backscreen.print("APPLY  ... hold still");
        else if (!ready) {
          if (get_imu_ok()) {
            float rem = (ESKF_STATIC_INIT_US * 1e-6f) - attitude_get_static_secs();
            if (rem < 0.0f) rem = 0.0f;
            backscreen.printf("APPLY (Hold still %.1fs)", rem);
          } else {
            backscreen.print("APPLY (IMU no signal)");
          }
        }
        else if (!on_ground) backscreen.print((getReplayMode() || is_demo_active())
                                              ? "APPLY  (hold still)" : "APPLY  (moving)");
        else                 backscreen.print("APPLY above=calibrate now");
        // 較正が必要なときは赤の ×。画面右上の × だけでは「何をすれば消えるのか」が
        // 分からないので、対処すべき項目に同じ色の印を並べて対応付ける。
        if (attitude_needs_apply() && attitude_get_rpy_enabled())
          draw_imu_row_dot(y, COLOR_RED);
        break;
      case IMU_MENU_RPYFUNC:
        // 姿勢表示・各種警報・自動トリム・風推定・姿勢ログを一括で ON/OFF する
        backscreen.printf("Roll/Pitch/Yaw func: %s",
                          attitude_get_rpy_enabled() ? "ON " : "OFF");
        draw_imu_row_dot(y, imu_row_col(imu_ok_rpy()));
        break;
      // 日常の運用では触らない 2 つ。実飛行での検証がまだなので、片方だけ切って
      // 切り分けられるよう残してある（上のマスタースイッチとは別物）。
      case IMU_MENU_AUTOROLL:
        backscreen.printf("Roll trim during flight: %s",
                          attitude_get_roll_trim_enabled() ? "ON " : "OFF");
        draw_imu_row_dot(y, imu_row_col(imu_ok_trim()));
        break;
      case IMU_MENU_WIND:
        backscreen.printf("Wind estimate: %s",
                          attitude_get_wind_enabled() ? "ON " : "OFF");
        draw_imu_row_dot(y, imu_row_col(imu_ok_wind()));
        break;
      case IMU_MENU_HEADER:
        // ヘッダー右の大きい枠。IAS* にすると案内を通る（GPS_TFT_map.ino の ias_guide_start）
        if (ias_setting_get()) backscreen.print("Header: IAS* (estimate)");
        else {
          backscreen.print("Header: ");
          draw_average_alpha_label(backscreen.getCursorX(), y, sel ? COLOR_MAGENTA : COLOR_BLACK);
        }
        break;
      case IMU_MENU_IASCURVE:
        backscreen.print("IAS* curve >");
        break;
      case IMU_MENU_NEXTPAGE:
        // ★ 丸は出さない。右上の丸が緑になる条件は全部このページの行に丸として出ているので、
        //   2/2 だけに原因が隠れることはもう無い（3 ページのころは自動ロールトリムが先のページにあった）。
        backscreen.printf("Next page (%s / ESKF) >", imu_sensor_name());
        break;
      case IMU_MENU_EXIT:     backscreen.print("Exit >>");              break;
    }
    y += mh;
  }

  // ---- 現在保存されているオフセット ----
  y += warn_shown ? 1 : 4;
  float lr, lp;
  attitude_get_level_offset(lr, lp);
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("stored offset  R%+.1f  P%+.1f", lr, lp);
  // その offset を APPLY した日時（JST。2026-11-27〜）。日付の警告（上の橙の行）は MM/DD しか出さないので、ここで年と時刻まで見る。
  //   日付が不明（測位していない所・リプレイ中に APPLY した、または一度も APPLY していない）なら全部 --、
  //   時刻だけ不明（2026-11-27 より前の設定ファイル）なら時刻だけ --:--。
  y += lh;
  backscreen.setCursor(2, y);
  {
    const uint32_t cd = attitude_get_calib_date();
    const int32_t  ct = attitude_get_calib_time();
    if (cd == 0)
      backscreen.print("applied  ----/--/-- --:--");
    else if (ct < 0)
      backscreen.printf("applied  %04u/%02u/%02u --:--", (unsigned)(cd / 10000),
                        (unsigned)(cd / 100 % 100), (unsigned)(cd % 100));
    else
      backscreen.printf("applied  %04u/%02u/%02u %02ld:%02ld", (unsigned)(cd / 10000),
                        (unsigned)(cd / 100 % 100), (unsigned)(cd % 100),
                        (long)(ct / 100), (long)(ct % 100));
  }

  backscreen.unloadFont();
  backscreen.pushSprite(0, 40);
}


// ============================================================
//  IMU / ESKF 2/2 — IMU の生値（上）と ESKF の状態（下）。見るだけ
// ============================================================
// ★ 生値を上に置く。マウントの向きを測りながら見る画面なので、「IMU が今どう見えているか」を
//   いちばん目に入る所に置き、ESKF はその下に分けてある（2026-11-05 までは 2/3 と 3/3 に分かれていた）。
// ★ ここに操作する項目を足さないこと。スイッチはページ1に集めてある（display_tft.h の IMU_MENU_*）。
//   行は画面を移るもの（戻る / Exit）だけ。
static void draw_imu_page2() {
  header_footer.fillScreen(COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 11);
  header_footer.print("IMU / ESKF  2/2");
  draw_imu_status_dot();
  header_footer.pushSprite(0, -10);

  backscreen.fillScreen(COLOR_WHITE);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);

  int y = 2;
  const int lh = 12;
  const float R2D = 180.0f / (float)M_PI;
  float g[3], a[3];
  get_imu_raw_gyro(g);
  get_imu_raw_accel(a);
  const float gn = sqrtf(g[0]*g[0]+g[1]*g[1]+g[2]*g[2]) * R2D;
  const float an = sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);

  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(2, y); backscreen.print("-- Gyro raw [deg/s] --"); y += lh;
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("X%+7.3f Y%+7.3f Z%+7.3f", g[0]*R2D, g[1]*R2D, g[2]*R2D); y += lh;
  backscreen.setCursor(2, y);
  // 静止中ならこの大きさが残留バイアス＋ノイズ（SCH16T は工場校正のゼロ点が乗る）。
  backscreen.setTextColor(gn < 0.5f ? COLOR_GREEN : COLOR_ORANGE, COLOR_WHITE);
  backscreen.printf("|w| %.3f deg/s", gn); y += lh;

  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(2, y); backscreen.print("-- Accel raw [m/s2] --"); y += lh;
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("X%+7.3f Y%+7.3f Z%+7.3f", a[0], a[1], a[2]); y += lh;
  // ★★ **|a| が加速度計の健全性そのもの。** 静止していれば姿勢に関係なく必ず 9.807。
  //   姿勢を変えながらこの値が動かないことを確かめるのが確実な判定。
  const float aerr = an - 9.80665f;
  backscreen.setCursor(2, y);
  backscreen.setTextColor(fabsf(aerr) < 0.10f ? COLOR_GREEN
                        : fabsf(aerr) < 0.30f ? COLOR_ORANGE : COLOR_RED, COLOR_WHITE);
  backscreen.printf("|a| %.3f  err%+.2f  (g=9.807)", an, aerr); y += lh + 2;

  const bool st = attitude_is_static();
  backscreen.setTextColor(st ? COLOR_GREEN : COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("STATIC: %s  %.1fs", st ? "YES" : "no ", attitude_get_static_secs());
  y += lh + 6;

  // ---- ESKF の状態（旧 3/3）----
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(2, y); backscreen.print("-- ESKF --"); y += lh;
  const bool ready = attitude_ready();
  backscreen.setTextColor(ready ? COLOR_GREEN : COLOR_ORANGE, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("%s   GNSS upd:%lu", ready ? "READY" : "INIT...",
                    (unsigned long)attitude_get_gnss_updates());
  draw_status_mark(backscreen, 232, y + 6, 4, imu_row_col(imu_ok_ready()));
  y += lh;

  float bg[3], ba[3];
  attitude_get_gyro_bias(bg);
  attitude_get_accel_bias(ba);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(2, y);
  // 上限（1.0deg/s）に張り付いていたら初期姿勢誤差を吸っている疑い
  backscreen.printf("bg %+5.2f %+5.2f %+5.2f d/s", bg[0]*R2D, bg[1]*R2D, bg[2]*R2D); y += lh;
  backscreen.setCursor(2, y);
  backscreen.printf("ba %+5.2f %+5.2f %+5.2f m/s2", ba[0], ba[1], ba[2]); y += lh + 2;

  // ヨーの信頼度。水平加速度がある間しか可観測にならず、等速直進では育つ。
  // 95%(2σ) で表記する。1σ のままだと「これ以下なら安心」と誤読されやすい。
  const float yacc = attitude_get_yaw_acc95_deg();
  backscreen.setTextColor(yacc < 10.0f ? COLOR_GREEN
                        : yacc < 40.0f ? COLOR_ORANGE : COLOR_RED, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("yaw acc +-%.0f deg(95%%) src:%s",
                    yacc, (attitude_get_yaw_source() == ATT_YAW_SRC_GNSS) ? "GNSS" : "none");
  y += lh + 2;

  float lr, lp;
  attitude_get_level_offset(lr, lp);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(2, y);
  // 較正した日（JST の MM/DD）も併記する。警告が出ていないときでも
  // 「いつ APPLY したのか」を人が確認できるようにしておく。--/-- は不明
  // （測位していない場所で APPLY した、または一度も APPLY していない）。
  const uint32_t cd = attitude_get_calib_date();
  if (cd) backscreen.printf("level offset R%+.1f P%+.1f %02u/%02u", lr, lp,
                            (unsigned)(cd / 100 % 100), (unsigned)(cd % 100));
  else    backscreen.printf("level offset R%+.1f P%+.1f --/--", lr, lp);
  y += lh + 4;

  // ---- メニュー（戻る / Exit）----
  // この行は y≈174 から。2 行で y≈204 まで（backscreen は 240px）。
  const int mh2 = 15;
  for (int i = 0; i < IMU2_MENU_COUNT; i++) {
    const bool sel = (imu2_cursor == i);
    backscreen.setCursor(2, y);
    backscreen.setTextColor(sel ? COLOR_MAGENTA : COLOR_BLACK, COLOR_WHITE);
    backscreen.print(sel ? ">" : " ");
    backscreen.setCursor(14, y);
    switch (i) {
      case IMU2_MENU_BACK:
        backscreen.print("< Back to page 1");
        break;
      case IMU2_MENU_EXIT:
        backscreen.print("Exit >>");
        break;
    }
    y += mh2;
  }

  backscreen.unloadFont();
  backscreen.pushSprite(0, 40);
}


// ============================================================
//  PONS Link（機体⇄ボート無線）の設定画面
//    ★ 無線方式に依存しない表示にしてある。CH と PROFILE は「数値」として
//      出すだけで、意味は無線層が決める。そのため「SF8」のような
//      方式固有の言い方はしていない。
// ============================================================
int wireless_cursor = 0;

// WIRELESS LINK の状態の色。この画面の右上のマークと、設定画面の Wireless 行（src/button.cpp）が両方これを見る。
uint16_t wireless_status_color() {
  const uint8_t m = link_get_mode();
  // OFF は意図的に切っている＝異常ではない。グレー（対象外）にする。
  if (m == LINK_MODE_OFF) return COLOR_GRAY;
  // モジュールが応答しない。送信も受信も語れないのでこれが最優先の赤。
  if (!link_module_alive()) return COLOR_RED;
  if (m == LINK_MODE_RX) {
    if (link_incompatible_format()) return COLOR_RED;
    return link_is_receiving() ? COLOR_GREEN : COLOR_ORANGE;   // 受信中 / NO SIGNAL
  }
  // 送信モード。送信前チェックの最中はまだ 1 回も送っていないのでオレンジ（＝いまは聴いている）。
  if (link_preflight_state() == LINK_PF_RUNNING) return COLOR_ORANGE;
  // 「直近に送出があったか」で見る（Sent は UART へ書けた回数でしかないため）。
  return (link_since_tx_ms() != 0xFFFFFFFFu) ? COLOR_GREEN : COLOR_ORANGE;
}

void draw_wireless(int cursor) {
  header_footer.fillScreen(COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 11);
  header_footer.print("WIRELESS LINK");
  // 設定画面の Wireless 行と同じ判定で右上のマークを描く。
  // 位置は IMU・REPLAY の画面の右上と同じ（このヘッダは y=-10 に置くので、y=9 だと上半分が画面の外だった）。
  draw_status_mark(header_footer, 228, 18, 6, wireless_status_color());
  header_footer.pushSprite(0, -10);

  backscreen.fillScreen(COLOR_WHITE);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextWrap(false);

  int y = 4;
  const int lh = 14;

  // ---- [0] モード ----
  const uint8_t mode = link_get_mode();
  const char* modestr = (mode == LINK_MODE_TX) ? "SENDER (aircraft)"
                      : (mode == LINK_MODE_RX) ? "RECEIVER (boat)"
                                               : "OFF";
  backscreen.setTextColor(cursor == 0 ? COLOR_BLUE : COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("%sMode    : %s", cursor == 0 ? ">" : " ", modestr);
  y += lh;

  // ---- [1] チャネル / [2] 拡散率 ----
  // 番号だけだと現地で何を選んでいるのか分からないので、実際の周波数と SF を出す。
  // CH0 = 920.8MHz、0.2MHz 刻み（CH12 = 923.2MHz。ここまでが休止 50ms 固定の帯域）。
  // 選べるのは帯域が重ならない 0/3/6/9/12 と、アッパーバンドの 15/21/27（link_proto.h）。
  // アッパーには UP を付ける（休止の決まりがかかり、SF9 以上は送る間隔が 1 秒より長い。SF11 は使えない）。
  const uint8_t ch = link_get_radio_ch();
  const bool ch_upper = link_radio_ch_upper(ch);
  backscreen.setTextColor(cursor == 1 ? COLOR_BLUE : COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("%sCh      : %u  (%.1f MHz)", cursor == 1 ? ">" : " ",
                    ch, 920.8f + 0.2f * ch);
  if (ch_upper) {
    backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    backscreen.print(" UP");
  }
  y += lh;
  // ★ 帯域幅（500kHz 固定）ではなく **送信時間と電波占有率** を出す。
  //   BW は変えられないので毎回出しても情報にならない。一方 SF は現地で
  //   「届かないから上げよう」と回す項目で、1 段上げると感度が 2.5dB 上がる代わりに
  //   **送信時間＝送信電流が約 1.7〜1.8 倍**になる（32 バイトで SF8 70ms/7% → SF10 209ms/21%）。
  //   その代償を**回すその場で**見せる。すぐ下の Group 行の注意書きと同じ考え方で、
  //   「変更してから警告するより、変更する前に見えているほうが効く」。
  //   占有率 [%] は送信時間 [ms] × 100 / 送る間隔（ローワーの 1Hz なら / 10。docs/pons_link.md §3）。
  //   ★ 送信時間は 32 バイトのフレームの実値（e220_airtime_ms）。アッパーは送る間隔も長くなる
  //     （link_tx_period_ms）。受信機でも送信機と同じ値を出す。
  //   ※ 文字数は従来の "(BW 500kHz)" と同じ 26 文字に収まる（最長 SF11）。
  {
    const uint8_t  prof = link_get_radio_profile();
    const uint16_t at   = e220_airtime_ms(prof);
    const uint32_t per  = link_tx_period_ms();
    backscreen.setTextColor(cursor == 2 ? COLOR_BLUE : COLOR_BLACK, COLOR_WHITE);
    backscreen.setCursor(2, y);
    backscreen.printf("%sSF      : %u  (%ums %u%%)", cursor == 2 ? ">" : " ",
                      e220_profile_to_sf(prof), at, (unsigned)(at * 100UL / per));
  }
  y += lh;
  // ★ グループ ID。**3 台とも同じ値**にすること。既定 0。
  //   同じ会場に別チームの PONS がいても取り違えないための識別子で、
  //   電波の設定ではなくペイロードの中身。モジュールへの書き込みは要らない。
  backscreen.setTextColor(cursor == 3 ? COLOR_BLUE : COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("%sGroup   : %c", cursor == 3 ? ">" : " ", link_group_letter(link_get_group()));
  y += lh;
  // ★ 常設の注意書き。変更してから警告するより、変更する前に見えているほうが効く。
  //   この 3 つが 1 台でもずれると症状は「無信号」で、現場では距離や故障と区別が付かない。
  backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.print(" ^ 3 units must match");
  y += lh;

  // ---- [4] 送信前チェックの手動再実行 ----
  // ★ 送信モードのときだけ意味がある。RX / OFF ではグレーにして、
  //   選んでも鳴らして断る（GPS_TFT_map.ino の case 4）。
  //   アンテナの向きや置き場所を変えながら雑音と他機を測り直すための入口。
  {
    const bool can_pf = (mode == LINK_MODE_TX);
    backscreen.setTextColor(cursor == 4 ? COLOR_BLUE
                                        : (can_pf ? COLOR_BLACK : COLOR_GRAY), COLOR_WHITE);
    backscreen.setCursor(2, y);
    backscreen.printf("%sPreflight: %s", cursor == 4 ? ">" : " ",
                      can_pf ? "re-run" : "(TX only)");
  }
  y += lh;

  // ---- [5] チャンネル調査（link.cpp の link_chscan_*）----
  // 選べるチャンネル（ローワー 5・アッパー 3）を聴いて、雑音と他の PONS を一覧にする。どのモードでも
  // 走るが、調べている約 75 秒は送信も受信も止まる（画面でも知らせる）。モジュール無応答ではグレー。
  // ※ 1 行増えたので、RX で Hold 行（リプレイ・デモ中）と Dest 行（目的地の不一致）が
  //   両方出ると、最下行の Return が画面の外へ押し出される（見えないが選べはする）。
  //   どちらも出るのは地上でチャンネルを選ぶ場面ではないので許容している。
  {
    const bool can_scan = link_module_alive();
    backscreen.setTextColor(cursor == 5 ? COLOR_BLUE
                                        : (can_scan ? COLOR_BLACK : COLOR_GRAY), COLOR_WHITE);
    backscreen.setCursor(2, y);
    backscreen.printf("%sCh scan  : %s", cursor == 5 ? ">" : " ",
                      can_scan ? "run (75s)" : "(no module)");
  }
  y += lh + 4;

  // ---- 状態 ----
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf(" RF format: %02X", (unsigned)LINK_W2_MAGIC);
  y += lh;

  // 無線モジュールが応答しているか。ここが NG なら以下の数値は意味を持たない。
  {
    const bool mod_ok = link_module_alive();
    backscreen.setTextColor(mod_ok ? COLOR_GREEN : COLOR_RED, COLOR_WHITE);
    backscreen.setCursor(2, y);
    backscreen.printf(" Module  : %s", mod_ok ? "OK" : "NO RESPONSE");
    if (mode != LINK_MODE_OFF) {
      draw_status_mark(backscreen, 232, y + 7, 4, mod_ok ? COLOR_GREEN : COLOR_RED);
    }
    y += lh;
  }

  // ★★ リプレイ中・デモ中は無線を「OFF 扱い」にしている（link.h）。
  //   **設定値は書き換えていない**ので、ここに理由を出さないと
  //   「RECEIVER のままなのに何も映らない」「Sent が増えない」の原因に辿り着けない。
  //   ここは**無線そのもののページ**なので、地図側と違って隠さず出すのが正しい。
  if (mode != LINK_MODE_OFF && link_rf_suppressed()) {
    backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    backscreen.setCursor(2, y);
    backscreen.printf(" Hold    : %s (%s)", getReplayMode() ? "replay" : "demo",
                      (mode == LINK_MODE_TX) ? "no TX" : "no mirror");
    draw_status_mark(backscreen, 232, y + 7, 4, COLOR_ORANGE);
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    y += lh;
  }

  if (mode == LINK_MODE_RX) {
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    backscreen.setCursor(2, y);
    // ★ ここは **直近 10 秒の平均** を主役にする。1 発ぶんの RSSI は数 dB
    //   ふらつくので、アンテナの向きや置き場所を現地で比べる用途には使えない。
    //   地図に出るアンテナ本数もこの値から決めている（link_rssi_bars）。
    if (link_is_receiving()) {
      const uint8_t bars = link_rssi_bars();
      backscreen.setTextColor(bars >= 2 ? COLOR_GREEN : COLOR_ORANGE, COLOR_WHITE);
      // 平均の窓はアッパーでは送る間隔に合わせて伸びる（10 発ぶん。link_rssi_avg10）
      backscreen.printf(" Signal  : %d dBm (%lus)  %u/3", link_rssi_avg10(),
                        (unsigned long)(link_nosignal_ms() / 1000), bars);
      draw_status_mark(backscreen, 232, y + 7, 4, COLOR_GREEN);
      backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    } else if (const uint8_t format = link_incompatible_format()) {
      backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
      backscreen.printf(" RF MISMATCH: RX %02X", (unsigned)format);
      draw_status_mark(backscreen, 232, y + 7, 4, COLOR_RED);
      backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    } else if (link_other_group_seen()) {
      // ★ 電波は届いていて、グループ ID だけが食い違っている。
      //   これを「無信号」と同じ表示にしてはいけない。原因に辿り着けなくなる。
      //   （SD が飛んで group が既定の A に戻ったときに、まさにこれが出る）
      backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
      backscreen.printf(" Signal  : GROUP %c FOUND", link_group_letter(link_other_group_id()));
      draw_status_mark(backscreen, 232, y + 7, 4, COLOR_ORANGE);
      backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    } else {
      // 未受信こそ WIRELESS LINK が三角（橙）になる主因なので、文字色と行末の三角で一目で分かるようにする。
      backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
      backscreen.print(" Signal  : NO SIGNAL");
      draw_status_mark(backscreen, 232, y + 7, 4, COLOR_ORANGE);
      backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    }
    y += lh;
    backscreen.setCursor(2, y);
    // ★ bad = magic は合ったのに検証に落ちた数＝**届いたが化けた**フレーム。
    //   Miss（seq の欠番）は「化けた」と「来なかった」を合算した数なので、
    //   この 2 つを並べて初めて原因が切り分けられる。
    //   bad が増える → 信号は届いている。アンテナの向き・位置・SF を見直す
    //   bad が増えず Miss だけ増える → 圏外・CH 違い・送信機が送っていない
    //   ログ（60 秒ごと）より速いので、アンテナを動かしながら見るのはこちら。
    //   ★ bad は uint32 なので素で出すと最大 10 桁になり、この行だけ
    //     40 文字まで伸びて右端が切れる。診断用の目安なので 4 桁で打ち止めにする。
    {
      const uint32_t bad = e220_bad_frames();
      if (bad <= 9999) backscreen.printf(" Rx/Miss : %u / %u  bad %lu",
                                         link_rx_count(), link_miss_count(),
                                         (unsigned long)bad);
      else             backscreen.printf(" Rx/Miss : %u / %u  bad 9999+",
                                         link_rx_count(), link_miss_count());
    }
    y += lh;
    backscreen.setCursor(2, y);
    // 直近 1 発の生の値。上の 10 秒平均との差が、ばらつきの大きさになる。
    backscreen.printf(" Last    : %d dBm", link_rssi());
    y += lh;
    backscreen.setCursor(2, y);
    // 環境雑音。限界 RSSI ≒ 雑音 + SF の SNR 閾値 なので、
    // これと上の RSSI の差が「あとどれだけ余裕があるか」になる。
    // 熱雑音は BW500kHz で約 -111dBm。-104dBm 程度なら静かな部類。
    // ★ 余裕（margin）をここに併記する。この行のコメントが言っている
    //   「これと上の RSSI の差が、あとどれだけ余裕があるか」を、
    //   引き算せずに読めるようにするため。
    //   本数（0〜3）は 3 段階しかないので、アンテナを少し動かしたときの
    //   変化が読めない。置き場所を A/B で比べるには dB の数字が要る。
    //   根拠は本数とまったく同じ（link_rssi_margin_db）。食い違わせない。
    {
      const int16_t nz = link_noise_dbm();
      // ★ 「受信中か」で分けること。margin != 0 で分けてはいけない。
      //   ちょうど限界ぴったり（0dB）も起こり得る値で、そのとき
      //   「受信していない」と同じ表示になってしまう。
      const bool    has_mg = link_is_receiving();
      const int8_t  mg = link_rssi_margin_db();
      if (nz && has_mg)     backscreen.printf(" Noise   : %d dBm  mgn %+ddB", nz, mg);
      else if (nz)          backscreen.printf(" Noise   : %d dBm", nz);
      else if (has_mg)      backscreen.printf(" Noise   : ---  mgn %+ddB", mg);
      else                  backscreen.print(" Noise   : ---");
    }
    y += lh;

    // 送信機の健康状態。受信側からは知りようがないので電波で運んでいる。
    // 飛ぶ前に気づきたい項目だけを載せてある（link_proto.h の status 設計）。
    const uint16_t st = link_sender_status();
    // ★ LINK_ST_TIME_WANTED（時刻をもらおうと聞いている）と時刻の精度のビットは故障ではないので、
    //   赤／OK の判定から外す（LINK_ST_NOT_FAULT）。SW OFF のまま USB（" 5V"）は電池の表示から出す。
    const uint16_t fault = st & (uint16_t)~LINK_ST_NOT_FAULT;
    if (link_is_receiving()) {
      backscreen.setTextColor(fault ? COLOR_RED : COLOR_GREEN, COLOR_WHITE);
      backscreen.setCursor(2, y);
      if (!fault) backscreen.print(" Sender  : OK");
      else {
        backscreen.print(" Sender  :");
        if (st & LINK_ST_SD_ERROR)    backscreen.print(" SD");
        if (st & LINK_ST_IMU_ERROR)   backscreen.print(" IMU");
        if (st & LINK_ST_NEEDS_APPLY) backscreen.print(" CAL");
        if (st & LINK_ST_BAT_LOW)     backscreen.print(" BAT");
        if (st & LINK_ST_GNSS_LOST)   backscreen.print(" GNSS");
        if (st & LINK_ST_PWR_FAULT)   backscreen.print(" PWR");
      }
      int sw_off_pct;
      if (link_get_sender_battery(sw_off_pct) == LINK_BATT_K_SW_OFF) {   // 送信機が SW OFF のまま USB
        backscreen.setTextColor(COLOR_DARKORANGE, COLOR_WHITE);
        backscreen.print(" 5V");
      }
      if (st & LINK_ST_TIME_WANTED) {     // 送信機が GNSS の時刻をもらおうと聞いている（link_assist.cpp）
        backscreen.setTextColor(COLOR_DARKORANGE, COLOR_WHITE);
        backscreen.print(" TIME?");
      }
      y += lh;
      if (link_dest_mismatch()) {
        backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
        backscreen.setCursor(2, y);
        // 送信機の目的地が受信機に無い（destinations.csv やパイロンの上書きが違う）なら別の文言
        backscreen.print(link_dest_missing() ? " Dest    : NOT IN THIS UNIT"
                                             : " Dest    : DIFFERS from sender");
        y += lh;
      }
    }
  } else if (mode == LINK_MODE_TX) {
    // 送信機側で唯一確かめられる**実際に送出できた回数**。
    // モジュールがビジーでスロットを捨てると、ここが経過秒数より少なくなる。
    const bool tx_held = link_rf_suppressed();
    const bool tx_sent = !tx_held && (link_since_tx_ms() != 0xFFFFFFFFu);
    backscreen.setTextColor(tx_sent ? COLOR_BLACK : COLOR_ORANGE, COLOR_WHITE);
    backscreen.setCursor(2, y);
    // ★ 抑止中に「Sending 1Hz」と書くと嘘になる。上の Hold 行と二重になるが、
    //   **断言している文のほうを直す**（Hold を見落としても誤解しない）。
    if (tx_held)      backscreen.print(" Sending : held (not on air)");
    else if (tx_sent) {
      const uint32_t per = link_tx_period_ms();
      if (per <= 1000) backscreen.print(" Sending : 1Hz (no uplink)");
      else             backscreen.printf(" Sending : %.1fs (no uplink)", per * 0.001f);
    }
    else              backscreen.print(" Sending : waiting (no TX yet)");
    draw_status_mark(backscreen, 232, y + 7, 4, tx_sent ? COLOR_GREEN : COLOR_ORANGE);
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    y += lh;
    backscreen.setCursor(2, y);
    backscreen.printf(" Sent    : %u", link_tx_count());
    y += lh;

    // ---- 送信前チェックの結果 ----
    // ★ 「送信機が 2 台いる」を送信機側で出せるのはここだけ。
    //   通常運転では送信の合間 mode 3 で寝ていて聴けないので、検出は受信機の
    //   seq 逆行に頼るしかなかった（link.h）。TX に入った直後の数秒だけ
    //   mode 0 で聴くことで、飛ぶ前に自分で確かめられるようにしてある。
    const LinkPreflightState pst = link_preflight_state();
    const uint8_t pf = link_preflight_flags();
    uint16_t pf_col = COLOR_GREEN;
    backscreen.setCursor(2, y);
    if (pst == LINK_PF_RUNNING) {
      pf_col = COLOR_ORANGE;
      backscreen.setTextColor(pf_col, COLOR_WHITE);
      backscreen.printf(" Preflt  : checking... %lus",
                        (unsigned long)((link_preflight_remain_ms() + 999) / 1000));
    } else if (pst != LINK_PF_DONE) {
      pf_col = COLOR_GRAY;
      backscreen.setTextColor(pf_col, COLOR_WHITE);
      backscreen.print(" Preflt  : not run");
    } else if (pf & LINK_PFF_PONS_SAME) {
      // 同じ CH/SF/Group に送信機が 2 台。受信側の表示（DUP_SENDER）と用語を揃える。
      // RSSI を添えるのは、隣で出ているのか遠くなのかで対処が変わるため。
      pf_col = COLOR_RED;
      backscreen.setTextColor(pf_col, COLOR_WHITE);
      backscreen.printf(" Preflt  : DUP SENDER %ddBm", link_preflight_pons_rssi());
    } else if (pf & LINK_PFF_PONS_OTHER) {
      pf_col = COLOR_RED;
      backscreen.setTextColor(pf_col, COLOR_WHITE);
      backscreen.printf(" Preflt  : PONS grp%c %ddBm",
                        link_group_letter(link_preflight_other_group()), link_preflight_pons_rssi());
    } else if (pf & LINK_PFF_BURST) {
      pf_col = COLOR_ORANGE;
      backscreen.setTextColor(pf_col, COLOR_WHITE);
      backscreen.print(" Preflt  : BUSY (bursts)");
    } else if (pf & LINK_PFF_NOISY) {
      pf_col = COLOR_ORANGE;
      backscreen.setTextColor(pf_col, COLOR_WHITE);
      backscreen.printf(" Preflt  : NOISY %d dBm", link_preflight_noise_med());
    } else if (pf & LINK_PFF_SKIPPED) {
      // モジュール無応答か、雑音を 1 つも取れなかった（RSSI バイト無効の疑い）。
      // どちらも「静かだった」ではないので、緑にしてはいけない。
      pf_col = COLOR_ORANGE;
      backscreen.setTextColor(pf_col, COLOR_WHITE);
      backscreen.print(" Preflt  : NOT MEASURED");
    } else {
      pf_col = COLOR_GREEN;
      backscreen.setTextColor(pf_col, COLOR_WHITE);
      backscreen.printf(" Preflt  : OK (%d dBm)", link_preflight_noise_med());
    }
    draw_status_mark(backscreen, 232, y + 7, 4, pf_col);
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    y += lh;
  }
  y += 4;

  // ---- [6] 戻る ----
  // ★ 項目を足したら**ここの番号も直すこと。**WIRELESS_MENU_COUNT・
  //   longPressCallback の case・この描画の 3 つが揃っていないと、
  //   カーソルが 2 箇所で反転したり、選べない項目ができたりする。
  backscreen.setTextColor(cursor == 6 ? COLOR_BLUE : COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(2, y);
  backscreen.printf("%sReturn", cursor == 6 ? ">" : " ");

  backscreen.unloadFont();
  // ★ **push_backscreen() を呼んではいけない。**あれは地図画面専用で、
  //   (1) y=50 に置く（詳細画面は y=40）ので上に 10px の隙間が残り、
  //       前の画面の切れ端がそこに居座る
  //   (2) VSI バーと draw_link_overlay() を重ねる。受信モードでは
  //       設定の上に受信枠の矩形まで描かれる
  //   詳細画面は自前で置く。フッタは誰も上書きしないので、ここで消す。
  backscreen.pushSprite(0, 40);
  if (ch_upper) {
    // UP 帯域（CH15/21/27）のデメリット（10 倍休止による送信間隔延長・SF11 不可）を下部 40px 帯に明示する。
    const uint32_t per = link_tx_period_ms();
    header_footer.fillScreen(COLOR_WHITE);
    header_footer.drawRect(2, 1, SCREEN_WIDTH - 4, 38, COLOR_ORANGE);
    header_footer.loadFont(AA_FONT_SMALL);
    header_footer.setTextWrap(false);
    header_footer.setCursor(8, 5);
    header_footer.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    header_footer.print("! UP BAND");
    header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
    header_footer.print(" (10x pause rule)");
    header_footer.setCursor(8, 21);
    header_footer.print("TX ");
    header_footer.setTextColor(per > 1000 ? COLOR_ORANGE : COLOR_BLACK, COLOR_WHITE);
    header_footer.printf("%.1fs/pkt", per * 0.001f);
    header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
    header_footer.print("  ");
    header_footer.setTextColor(COLOR_ORANGE, COLOR_WHITE);
    header_footer.print("no SF11 (max 10)");
    header_footer.unloadFont();
    header_footer.pushSprite(0, SCREEN_HEIGHT - 40);
  } else {
    tft.fillRect(0, SCREEN_HEIGHT - 40, SCREEN_WIDTH, 40, COLOR_WHITE);
  }
}

void draw_imudetail(int page) {
  switch (page % IMU_PAGE_COUNT) {
    case 0:  draw_imu_page1(); break;   // 較正（SETPITCH/APPLY）と姿勢機能のスイッチ
    default: draw_imu_page2(); break;   // IMU の生値と ESKF の状態
  }
}




// ============================================================
//  PONS Link の受信モード表示
// ============================================================

// 1bit マスクを指定色で描く。0 のビットは透明（背景をそのまま残す）。
// 色を後から与えられるのがマスクを使う理由そのもの（link_icons.h 参照）。
void draw_mask(TFT_eSprite &spr, int x, int y, int w, int h,
               const uint8_t* data, uint16_t color) {
  const int rowbytes = (w + 7) / 8;
  for (int j = 0; j < h; j++) {
    for (int i = 0; i < w; i++) {
      uint8_t b = pgm_read_byte(&data[j * rowbytes + (i >> 3)]);
      if (b & (0x80 >> (i & 7))) spr.drawPixel(x + i, y + j, color);
    }
  }
}

// 受信モードの色。MIRROR = ティール、NO SIGNAL = 赤。
static uint16_t link_frame_color() {
  return (link_display_state() == LINK_DISP_MIRROR) ? COLOR_CYAN : COLOR_RED;
}

// 受信枠を「いま描くか」。新鮮なあいだは出し続け、古くなったら点滅させる。
// ★ **無信号のあいだも点滅させる**（0.988）。出しっぱなしだと見ているうちに
//   風景になって気づけず、地図の端が常に赤くて読みにくい。
// ★ 地図とヘッダで**同じ判定を通すこと**（別々に書くと片方だけ点滅する）。
//   色は link_frame_color()、出す／出さないはここ。切れかけと無信号で速さは
//   変えない（違いは色で示す。周期の根拠は settings.h の LINK_FRAME_BLINK_MS）。
static bool link_frame_visible() {
  if (link_age_ms() <= link_stale_ms()) return true;   // アッパーでは送る間隔に合わせて伸びる
  return (millis() / LINK_FRAME_BLINK_MS) % 2 == 0;
}

// 無線アイコンの位置。draw_link_icons() と draw_link_rssi_value() で共通。
static const int LINK_ICON_RY = 51;                        // 電波アイコンの上端
static const int LINK_ICON_IX = VSI_X - 3 - ICON_PLANE_W;  // 役割アイコンの左端

// 受信強度の数値（例: -60dBm）をアンテナの真上に小さく黒で（2026-11-23、ユーザー）。
//   値は本数と同じ **直近 10 秒の平均**（link_rssi_avg10）。1 発ぶんだと数 dB 跳ねて
//   本数と食い違って見えるため。受信できていない（×）・故障・送信モード・リプレイ／デモ中は出さない。
//   y = 43..49（GLCD の数字は 7 行なので 50 が空いてアイコンに触れない）。
// ★ **右旋回の deg/s（y=15..49）より背面に置く**（deg/s の方が重要。ユーザー）。そのため
//   draw_link_icons()（push のときに重ねる）ではなく、地図を描くときに .ino から
//   draw_degpersec() の**直前**に呼ぶ。順番を入れ替えると deg/s の下端が数字に隠れる。
void draw_link_rssi_value() {
  if (!link_live_ui_ok()) return;
  if (link_get_mode() != LINK_MODE_RX) return;
  if (!link_module_alive() || !link_is_receiving()) return;
  const int8_t r = link_rssi_avg10();
  if (r == 0) return;
  char rs[8];
  snprintf(rs, sizeof(rs), "%ddBm", (int)r);
  backscreen.unloadFont();
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_BLACK);
  const int tw = (int)strlen(rs) * 6;
  backscreen.setCursor(LINK_ICON_IX + (ICON_PLANE_W - tw) / 2, LINK_ICON_RY - 8);
  backscreen.print(rs);
}

// 地図の右上に [無線アイコン][役割アイコン] を置く（2026-11-17 に左上から移した。高さは同じ）。
// 役割アイコン（船／飛行機）は点滅させない（2026-11-19。下の ★ を参照）。
//
// ★ **リプレイ中・デモ中はここへ来ない**（draw_link_overlay が先に return する）。
//   0.978〜0.984 の「リプレイ中は灰色の弧 1 本」は畳んだ —
//   **役割アイコンが出ること自体が「そのとき送信機だった」に見える**。
//   戻すなら、再生中の画面に無線の役割を描いてよいのかから考え直すこと。
static void draw_link_icons() {
  const uint8_t mode = link_get_mode();
  if (mode == LINK_MODE_OFF) return;    // アイコンが無いこと自体が「無線オフ」の表示

  const bool rx = (mode == LINK_MODE_RX);
  const uint16_t col = rx ? COLOR_CYAN : COLOR_ORANGE;

  // ★ 右端は VSI_X で止める。x = VSI_X 以降は VSI が backscreen の push 前に合成されて上書きする
  //   （draw_link_overlay() の右辺の ★ と同じ理由）。
  //   横幅を食わないよう、右端列（ix..VSI_X-3）に縦積みする:
  //     y=15..49  : draw_degpersec()（右旋回時の箱）
  //     y=43..49  : 受信強度の数値（draw_link_rssi_value。上の箱より背面）
  //     y=51..65  : 電波アイコン（強度 19x15。または FAIL）
  //     y=67..98  : 役割アイコン（船/飛行機 32x32）
  //     y=96..103 : CH-SF-Group（例: 6-8-A）
  //     y=105〜   : 地図スケール（try_draw_km_distance は 125px 以内に制限）
  const int ry = LINK_ICON_RY;                         // 電波アイコンの上端（deg/s 箱 y=15..49 の下）
  const int y  = 67;                                   // 役割アイコンの上端
  const int ix = LINK_ICON_IX;                         // 役割アイコンの左端（ICON_BOAT_W も同じ 32）
  const int x  = ix + (ICON_PLANE_W - ICON_RSSI_W) / 2;// 電波アイコンは役割アイコンの上で中央揃え

  // 無線アイコン。**受信と送信で絵そのものを変える**（docs/pons_link.md §5）。
  //   受信 … アンテナ 0〜3 本。本数と色の両方で強度を示す。
  //   送信 … 飛行機から出ていく電波の弧。
  //     ★ ここにアンテナ本数を出してはいけない。送信側には受信の手段が無く、
  //       強度を測っていないのに測ったように見せることになる。
  //       弧は「今送れた」ことだけを示し、送出のたびに 1 回膨らむ。
  //   どちらも、切れているときは 0 の絵の上に赤い×を重ねる。
  //   「弱い」と「切れている」を色だけで区別させないため。
  uint8_t  level = 0;                      // 受信=本数 / 送信=弧の数
  uint16_t rcol  = COLOR_GRAY;
  bool     lost  = true;
  const bool failed = !link_module_alive();   // モジュール自体が応答していない
  const uint8_t* const* icons = rx ? ICON_RSSI_BARS : ICON_TX_WAVES;

  if (failed) {
    // 強度も送出も語れない。下で FAIL の文字に差し替える。
  } else if (!rx && link_preflight_state() == LINK_PF_RUNNING) {
    // ★ 送信前チェックの最中。まだ 1 回も送っていないので、下の分岐に落とすと
    //   「弧 0 本＋赤い×」＝送れていない、に見えてしまう。故障と区別できないので
    //   専用の見た目にする。橙の弧 1 本＝「今は聴いている」。
    level = 1;
    rcol  = COLOR_ORANGE;
    lost  = false;
  } else if (!rx) {
    // 送出の直後だけ弧を伸ばす。脈動が止まる＝送れていない、が一目で分かる。
    const uint32_t since = link_since_tx_ms();
    level = (since == 0xFFFFFFFFu) ? 0 : (since < LINK_TX_PULSE_MS ? 3 : 1);
    rcol  = COLOR_GREEN;
    lost  = (level == 0);                  // 一度も送れていないなら×を出す
  } else if (link_is_receiving()) {
    level = link_rssi_bars();
    rcol  = (level >= 2) ? COLOR_GREEN : COLOR_ORANGE;
    lost  = false;
  }
  // ★ **モジュール故障だけは強度アイコン＋赤× にしない。** あの × は
  //   「弱い／届いていない」にも付くので、**地上で直すべき故障**と
  //   **運用上の無信号**が同じ絵になってしまう。前者だけがピンクの FAIL。
  //   飛行中に直せるものではないが、「テレメトリを信用しない」の判断が変わる。
  if (!failed) {
    draw_mask(backscreen, x, ry, ICON_RSSI_W, ICON_RSSI_H, icons[level], rcol);
    if (lost) draw_mask(backscreen, x, ry, ICON_RSSI_W, ICON_RSSI_H, ICON_RSSI_X, COLOR_RED);
  }

  // 役割アイコン。送信・受信とも点滅させない（2026-11-19、ユーザー）。
  // ★ 0.990〜11/18 は受信モードだけ船を blink_1s で点滅させていた（左上にあった頃、受信機であることに目を引くため）。
  //   送信側は電波の弧が送るたびに脈動するのに、受信側は役割アイコンの方が点滅していて、
  //   動くものが逆で鬱陶しかった。受信機であることは船の絵と色（シアン）・受信枠で分かり、
  //   受け取れているかはアンテナの本数と × が示す。点滅を戻すなら役割ではなく電波アイコンの側で考える。
  if (rx) draw_mask(backscreen, ix, y, ICON_BOAT_W,  ICON_BOAT_H,  ICON_BOAT,  col);
  else    draw_mask(backscreen, ix, y, ICON_PLANE_W, ICON_PLANE_H, ICON_PLANE, col);

  // 役割アイコンの真上に直近の送受信周期 [s] を重ねて表示（例: 1.0s, 2.1s）。
  // 平均化せず、最後に送受信した時の1個前からの経過時間をそのまま出す。
  {
    const uint32_t iv_ms = rx
        ? (link_is_receiving() ? link_rx_interval_ms() : 0)
        // 送信側も受信側の link_is_receiving() と同じ時間（link_nosignal_ms）で古い値を捨てる。
        //   送れなくなったあとも最後の周期（例 1.0s）が出続けると、送れているように見えるため。
        : ((!link_rf_suppressed() && link_preflight_state() != LINK_PF_RUNNING
            && link_since_tx_ms() < link_nosignal_ms())
            ? link_tx_interval_ms() : 0);
    if (iv_ms > 0) {
      char per_str[8];
      snprintf(per_str, sizeof(per_str), "%.1fs", iv_ms / 1000.0f);
      backscreen.unloadFont();
      backscreen.setTextSize(1);
      backscreen.setTextColor(COLOR_BLACK);
      const int tw = (int)strlen(per_str) * 6;
      const int tx = ix + (ICON_PLANE_W - tw) / 2;
      backscreen.setCursor(tx, y);
      backscreen.print(per_str);
    }
  }

  // ★ 故障のときだけ、強度アイコンの代わりに電波アイコンの位置（役割アイコンの上）へ FAIL を出す。
  //   内蔵フォントで描くので、先に unloadFont() する（抜けるときは下で地図用フォントに戻す）。
  if (failed) {
    backscreen.unloadFont();
    backscreen.setTextColor(COLOR_PINK, COLOR_WHITE);
    backscreen.setTextSize(1);
    backscreen.setCursor(ix + ICON_PLANE_W - backscreen.textWidth("FAIL"), ry + (ICON_RSSI_H - 8) / 2);
    backscreen.print("FAIL");
    // ★ **色を戻す。** このファイルの作法（draw_gnss_disconnect_warning /
    //   draw_warn_mute_banner も描き終わりに黒へ戻している）。いまの下流は
    //   begin_notice_box() が自分で色を設定するので実害は無いが、色を設定せずに
    //   print する箇所が後から足された日にピンクで出る。
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  }

  // ライブ配信の印（受信機だけ。live.h。2026-11-23〜）。電波のアイコンの左に「LIVE」。
  //   緑 = PC へ流している（直近 3 秒に行を書けた）/ 赤 = PC が読んでいないので行を捨てている / 出さない = 流していない。
  // ★ ここ（ふだんの描き直し）でだけ描く。色が変わっても別に描き直さない（ミラー中の地図はフレームを受けた直後だけ描く。
  //   TFT のバスの雑音を受信に重ねないため。docs/pons_live_stream_plan.md §4.6）。変わるのは最大 1 秒遅れるだけ。
  // ★ 受信機の側の状態（電波のアイコンと同じ種類）なので、docs/pons_link.md §5.1「ミラー中に自機の状態を混ぜない」の例外。
  if (rx) {
    const uint8_t lm = live_mark_state();
    if (lm) {
      const uint16_t lc = (lm == 1) ? COLOR_GREEN : COLOR_RED;
      const int lw = 4 * 6 + 3, lh = 11;                    // 内蔵フォント 6x8 の 4 文字＋左右の余白
      const int lx = x - 4 - lw, ly = ry + (ICON_RSSI_H - lh) / 2;
      backscreen.unloadFont();
      backscreen.setTextSize(1);
      backscreen.fillRect(lx, ly, lw, lh, lc);
      backscreen.setTextColor(COLOR_WHITE, lc);
      backscreen.setCursor(lx + 2, ly + 2);
      backscreen.print("LIVE");
      backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    }
  }

  // 設定の一致確認（CH - SF - Group）。
  // 役割アイコンのすぐ下（y+29 = 96..103）に、一番小さいデフォルトフォント（GLCD 8px）で
  // 右端を役割アイコンの右端にそろえて表示（例: 3-9-B）。
  // 役割アイコンのピクセル下端（y+26..27）とは重ならない。
  char cfg_str[16];
  snprintf(cfg_str, sizeof(cfg_str), "%u-%u-%c",
           link_get_radio_ch(),
           e220_profile_to_sf(link_get_radio_profile()),
           link_group_letter(link_get_group()));
  backscreen.unloadFont();
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_BLACK);
  backscreen.setCursor(ix + ICON_PLANE_W - backscreen.textWidth(cfg_str), y + 29);
  backscreen.print(cfg_str);
  // ★ 地図用フォントに戻して抜ける（このファイルの約束）。
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// 地図を覆う情報ボックスの間引き。3 秒のうち 2 秒だけ出す（残り 1 秒は地図を見せる）。
// ★ 枠の点滅（link_frame_visible）とは目的が違う。あちらは**気づかせる**ための点滅で、
//   こちらは**隠し続けない**ための間引き。数字を読む時間を作るのが目的。
static bool banner_visible() { return (millis() / 1000) % 3 != 2; }

// 地図に重ねる通知ボックスの枠を描き、**続けて描く文字の色も枠色に揃える**。
// 中身（フォント・カーソル・文字列）は呼び出し側が描く。
// ★ 二重枠にしているのは、地図の線の上でも枠として読めるようにするため。
// ★ 縦位置は settings.h の NOTICE_Y_*（同時に出ても重ならないよう並べてある）。
static void begin_notice_box(int x, int y, int w, int h, uint16_t col) {
  notice_reserve(y, h);
  backscreen.fillRect(x, y, w, h, COLOR_WHITE);
  backscreen.drawRect(x,     y,     w,     h,     col);
  backscreen.drawRect(x + 1, y + 1, w - 2, h - 2, col);
  backscreen.setTextColor(col, COLOR_WHITE);
}

// 地図の中央寄りに出す **2 行のポップアップ**（無信号 / 送信機 2 台 / 送信前チェック）。
// 枠の大きさも文字の位置も 3 つで共通なので、違うのは縦位置と文言だけにしてある。
// ★ フォントは地図用（AA_FONT_SMALL）のまま抜ける（draw_gnss_disconnect_warning() と同じ約束）。
//   いまは後に描く箱がどれも自分で読み直すので見た目は変わらないが、unloadFont() で抜けると
//   後から足した描画が内蔵フォントになる。
static void draw_notice_2lines(int y, uint16_t col, const char *l1, const char *l2) {
  const int bx = 10, bw = SCREEN_WIDTH - 20, bh = 44;
  begin_notice_box(bx, y, bw, bh, col);
  backscreen.setTextSize(1);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setCursor(bx + 10, y +  8);  backscreen.print(l1);
  backscreen.setCursor(bx + 10, y + 24);  backscreen.print(l2);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// 電波が途切れている間、消せないポップアップを出す（docs/pons_link.md §5）。
// ボタンでも消せないのは、消したまま忘れる事故を防ぐため。
// ★ **点滅させても「消せない」は保たれる**（必ず戻ってくる）。無信号中は自機表示に
//   戻っているので、出しっぱなしだと背景の地図が読めない。
// ★ **警報ミュートのバナーと同時に出る**（warn_muted_off_mount() が false を
//   返すのはミラー中だけ）。縦位置は settings.h の NOTICE_Y_* に並べてある。
//   この段は送信前チェックと共用（受信モードと送信モードは排他）。
// ★ 受けているのに機体の GNSS が止まって自機の値を出している間（link_sender_gnss_down）もこの箱（2026-12-10〜）。
static void draw_link_nosignal_box() {
  notice_reserve(NOTICE_Y_LINK_STATE, 44);   // 点滅で消えている相も押さえる（上の notice_reserve の ★）
  if (!banner_visible()) return;
  if (const uint8_t format = link_incompatible_format()) {
    char detail[24];
    snprintf(detail, sizeof(detail), "RX %02X / LOCAL %02X", (unsigned)format, (unsigned)LINK_W2_MAGIC);
    draw_notice_2lines(NOTICE_Y_LINK_STATE, COLOR_RED, "RF FORMAT MISMATCH", detail);
  } else if (link_sender_gnss_down()) {
    draw_notice_2lines(NOTICE_Y_LINK_STATE, COLOR_RED, "SENDER GNSS LOST.", "SHOWING OWN DATA.");
  } else {
    draw_notice_2lines(NOTICE_Y_LINK_STATE, COLOR_RED, "RECEIVER MODE.", "NO SIGNAL.");
  }
}

// 送信機が 2 台いるときのポップアップ（受信モードのみ・地図画面のみ）。
//
// ★ **これが無いと、飛行中に検出できる唯一の場所に表示が無い状態だった。**
//   送信機は送信の合間 mode 3 で寝ていて受信できないので、「同じ CH/SF/Group に
//   TX が 2 台いる」を飛行中に検出できるのは受信機だけ。にもかかわらず
//   link_dup_sender() はどこからも呼ばれておらず、音が 1 回鳴るのと
//   60 秒ログに残るだけだった（TX 側のプリフライトには表示があるのに、
//   飛行中に効く RX 側に無い、という逆転が起きていた）。
//
// この状態ではミラー表示が 2 機ぶんのテレメトリを交互に映すので、
// **画面の値そのものが信用できない**。地図を覆ってでも知らせる価値がある。
// 出しっぱなしにはならない。link_dup_sender() は最後の検出から
// LINK_DUPSENDER_HOLD_MS で false に戻るので、2 台目を止めれば自然に消える。
static void draw_link_dupsender_box() {
  draw_notice_2lines(NOTICE_Y_DUP_SENDER, COLOR_RED,
                     "DUP SENDER !!", "2 TX ON SAME CH/GROUP");
}

// 上の箱が出ているか。draw_link_overlay() の分かれ道と同じ条件（そこもこれを使う）。
// ★ 充電ポップアップ（NOTICE_Y_CHG_POPUP 82..146）と段が重なる（96..139）。2026-11-23 に充電ポップアップを受信の
//   ミラー中も出すようにしたので、同時に出うる。送信機 2 台のほうが大事なので、出ている間は充電ポップアップを出さない。
static bool link_dupsender_box_shown() {
  return link_live_ui_ok() && link_get_mode() == LINK_MODE_RX && screen_mode == MODE_MAP &&
         link_display_state() != LINK_DISP_NOSIGNAL && link_dup_sender();
}

// 送信前チェックのポップアップ（送信モードのみ・地図画面のみ）。
//   点検中 : 橙枠。「今は聴いている」＝送信していないことを明示する
//   警告   : 赤枠。判定が出てから LINK_PF_WARN_SHOW_MS の間だけ出す
// ★ 出しっぱなしにはしない。送信は続いているので、地図を覆い続ける理由が無い。
//   見逃しても WIRELESS 画面と log.txt に残る。
static void draw_link_preflight_box() {
  const LinkPreflightState st = link_preflight_state();
  const uint8_t f = link_preflight_flags();
  const bool running = (st == LINK_PF_RUNNING);
  if (!running) {
    if (st != LINK_PF_DONE || f == LINK_PFF_OK) return;
    if (link_preflight_since_done_ms() > LINK_PF_WARN_SHOW_MS) return;
  }

  // ここは**文言を選ぶだけ**にして、描画は draw_notice_2lines() に任せる。
  const char *l1, *l2;
  char buf[32];                              // 値を埋める行だけここへ組む
  if (running) {
    l1 = "CHECKING CHANNEL...";
    snprintf(buf, sizeof(buf), "%lus  (not sending yet)",
             (unsigned long)((link_preflight_remain_ms() + 999) / 1000));
    l2 = buf;
  } else if (f & LINK_PFF_PONS_SAME) {
    // 一番まずい状態。同じ CH/SF/Group にもう 1 台 TX がいる＝送信機が 2 台。
    l1 = "ANOTHER SENDER";   l2 = "ON THIS CHANNEL !!";
  } else if (f & LINK_PFF_PONS_OTHER) {
    l1 = "OTHER PONS FOUND";
    snprintf(buf, sizeof(buf), "group %c  - change CH", link_group_letter(link_preflight_other_group()));
    l2 = buf;
  } else if (f & LINK_PFF_BURST) {
    l1 = "CHANNEL BUSY.";    l2 = "SOMETHING IS SENDING.";
  } else if (f & LINK_PFF_NOISY) {
    l1 = "CHANNEL NOISY.";
    snprintf(buf, sizeof(buf), "%d dBm  - change CH", link_preflight_noise_med());
    l2 = buf;
  } else {                                   // LINK_PFF_SKIPPED
    // 「静かだった」ではなく「測れなかった」。合格と混同させない。
    l1 = "CH CHECK FAILED.";  l2 = "COULD NOT MEASURE.";
  }
  draw_notice_2lines(NOTICE_Y_LINK_STATE, running ? COLOR_ORANGE : COLOR_RED, l1, l2);
}

// 無線のオーバーレイ。push_backscreen() から必ず通る。
//   ・枠とポップアップは**受信モードだけ**。表示の意味が入れ替わるのは受信側なので。
//   ・アイコンは**送信モードでも出す**（地図画面のみ）。
//     ★ 機体側にこそ「今ちゃんと出ているか」を示すものが要る。
//       上りが無い以上、送信機は届いたかどうかを知りようがないので、
//       せめて「モジュールが生きていて送出できている」ことは見せる。
//       ここを受信モード限定にしていると ICON_PLANE が一度も描かれない。
static void draw_link_overlay() {
  // ★★ **リプレイ中・デモ中は無線の表示を一切出さない**（link.h / docs §5）。
  //   枠・アイコン・ポップアップはどれも「いま電波が出ているか／届いているか」で、
  //   再生中の画面の数字とは無関係。出どころは `REPLAY` / `REPLAY RX` バッジが担う。
  if (!link_live_ui_ok()) return;
  const uint8_t mode = link_get_mode();
  if (mode == LINK_MODE_OFF) return;

  if (mode == LINK_MODE_TX) {
    if (screen_mode == MODE_MAP) {
      draw_link_icons();
      // ★ 送信モードでもポップアップを出す唯一の場面。
      //   枠（常設）とは別物で、こちらは飛ぶ前の数秒だけ。
      draw_link_preflight_box();
    }
    return;
  }

  const uint16_t col = link_frame_color();

  // 3 秒以上古くなったら点滅させる（切れかけ・無信号とも。docs/pons_link.md §5）。
  if (link_frame_visible()) {
    // ★★ **右辺は描かない。** x = VSI_X 以降は VSI が占める領域で、VSI は
    //   backscreen の push より**後**に TFT へ直接 push される
    //   （GPS_TFT_map.ino。airdata 更新ごと ≒ 40Hz）。そのため右辺だけが
    //   「出てすぐ消える」点滅になっていた（実機 2026-09-27）。
    //   上辺・下辺も VSI_X で止める（VSI は全高を占めるため）。
    backscreen.fillRect(0, 0,                    VSI_X, 2, col);              // 上辺
    backscreen.fillRect(0, BACKSCREEN_SIZE - 2,  VSI_X, 2, col);              // 下辺
    backscreen.fillRect(0, 0,                    2, BACKSCREEN_SIZE, col);    // 左辺
  }
  if (screen_mode == MODE_MAP) {
    draw_link_icons();
    if (link_display_state() == LINK_DISP_NOSIGNAL) draw_link_nosignal_box();
    // ★ 送信機が 2 台。ミラーの値そのものが信用できないので、
    //   目的地の不一致より先に出す（同じ場所を使うため排他）。
    else if (link_dupsender_box_shown()) draw_link_dupsender_box();
    // ★ 目的地／ナビモードが送信側と違う。
    //   受信側の警告は自分で再計算する方式なので、目的地が違うと
    //   **コース警告だけが静かにずれる**（計算は正しいのに結果が違う）。
    //   一番たちの悪い壊れ方なので、地図上に出して気づけるようにする。
    else if (link_dest_mismatch()) {
      const int bx = 10, by = 200, bw = SCREEN_WIDTH - 20, bh = 22;
      notice_reserve(by, bh);
      backscreen.fillRect(bx, by, bw, bh, COLOR_WHITE);
      backscreen.drawRect(bx, by, bw, bh, COLOR_ORANGE);
      backscreen.setTextColor(COLOR_ORANGE, COLOR_WHITE);
      backscreen.setTextSize(1);
      backscreen.setCursor(bx + 6, by + 7);
      // 受信機に無い目的地なら、受信機は「未選択」にしてある（link_sync_destination）
      backscreen.print(link_dest_missing() ? "SENDER DEST NOT IN THIS UNIT"
                                           : "DEST DIFFERS FROM SENDER");
    }
  }
}

// GNSS モジュール自体の接続断（要再起動）を知らせる警告。
// push_backscreen() の最後、draw_link_overlay() より後に呼ぶことで必ず最上位レイヤーにする。
// 以前は draw_nomapdata() の中でこれより先に描いており、LINK アイコンやコンパスの
// N/E/S/W など後から重なる要素に隠れていた。不透明の背景を敷いて完全に上書きする。
// ★★ **ミラー中は出さない**（0.991）。これは**自機の**モジュールの話で、画面に出て
//   いる数字は機体のもの。受信できている間は「送信機の画面の再現」が主旨なので、
//   自機の GNSS の都合でその画面を覆ってはいけない（CLAUDE.md の
//   「ミラー中に自機の状態を混ぜない」）。
//   ★ 音（gnss_conn_tick の下降 2 音）とログは止めない。自機の GNSS が死んだことを
//     飛行中に知る手段がほかに無く、ボート自身の位置と received/ の own_lat/own_lon が
//     止まるため。無信号へ落ちればこの箱も復活する（そのときは自機表示に戻るので）。
// GNSS 断線の箱を出すか。警報ミュートの段の位置もこれで決める（同じ条件を 2 か所に書かない）。
static bool gnss_disconnect_warning_shown() {
  if (get_gnss_connection() || getReplayMode() || is_demo_active()) return false;
  return !link_mirror_active();
}

// 意図して直さない（2026-11-14 の監査）: 文字の Y（50/66/82）は直書き。NOTICE_Y_GNSS_LOST を変えるときは合わせる
static void draw_gnss_disconnect_warning() {
  if (!gnss_disconnect_warning_shown()) return;
  const int bx = 5, by = NOTICE_Y_GNSS_LOST, bw = SCREEN_WIDTH - 10, bh = 56;
  begin_notice_box(bx, by, bw, bh, COLOR_MAGENTA);
  backscreen.setTextSize(1);
  // フォントを明示的に指定する。指定しないと直前の描画が unloadFont() 済みの
  // デフォルトフォントを引き継ぎ、一瞬だけ小さいフォントで描かれることがある。
  backscreen.loadFont(AA_FONT_SMALL);
  // println の改行はカーソル x を 0 に戻してしまうため、各行で setCursor し直して
  // 枠の左辺（x=5,6 の 2px 分）と重ならないよう左マージンを揺れさせない。
  backscreen.setCursor(12, 50);
  backscreen.print("NO GNSS connection !!");
  backscreen.setCursor(12, 66);
  backscreen.print("Try power off then on.");
  backscreen.setCursor(12, 82);
  backscreen.print("Please contact developer.");
  backscreen.unloadFont();
  // ★ **地図用フォントに戻して抜ける。** ここはフレームの最後（push_backscreen）で
  //   走るので、戻さないと**次のフレームの draw_gs_track() が内蔵フォントのまま**
  //   "GS" や "Pavg" を描き始める（小さい字になる）。
  //   このファイルの約束（display_tft.cpp の「呼び出し側は地図用フォントを
  //   期待している」）に合わせる。
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// 警告音を抑制していることを地図に出す。
// ★ **「なぜ静かなのか」を画面で示すためのもの。** 抑制は「充電中 かつ マウント外れ」
//   のときだけで（GPS_TFT_map.ino の warn_muted_off_mount）、機体に載せて水平に
//   戻せば自動で解除される。解除操作を覚えておく必要は無い。
// ★ 縦位置は settings.h の NOTICE_Y_*（GNSS 断線・無信号と 3 つ同時に出ても
//   重ならないよう並べてある）。
// ★ 点滅させる（banner_visible）。情報表示なので地図を隠し続けない。
static void draw_warn_mute_banner() {
  if (!warn_muted_off_mount()) return;
  // 充電ポップアップの上。GNSS 断線の箱（44..99）と重なるときだけ元の段へ下ろす（settings.h の NOTICE_Y_WARN_MUTE）
  const int by = gnss_disconnect_warning_shown() ? NOTICE_Y_WARN_MUTE_LOW : NOTICE_Y_WARN_MUTE;
  const int bx = 5, bw = SCREEN_WIDTH - 10, bh = 40;
  notice_reserve(by, bh);   // 点滅で消えている相も押さえる
  if (!banner_visible()) return;
  begin_notice_box(bx, by, bw, bh, COLOR_ORANGE);
  // フォントを明示する。ここはフレームの最後（push_backscreen）で走るので、
  // 直前の描画が unloadFont() 済みだと内蔵フォントで描かれてしまう。
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setCursor(12, by + 5);
  backscreen.print("IN MUTE DUE TO");
  backscreen.setCursor(12, by + 21);
  backscreen.print("CHARGING + OFF MOUNT");
  // ★ 地図用フォントと色に戻して抜ける（このファイルの約束）。
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// 電源経路の異常（power.cpp）。消せない・点滅させない。
// ★ ミラー中・リプレイ中・デモ中も出す。**自機が発熱している**という話で、画面に出して
//   いる数字の話ではないので「ミラー中に自機の状態を混ぜない」の例外（docs/pons_power.md）。
static void draw_power_fault_warning() {
  if (!power_fault_active()) return;
  const int bx = 5, by = NOTICE_Y_PWR_FAULT, bw = SCREEN_WIDTH - 10, bh = 40;
  begin_notice_box(bx, by, bw, bh, COLOR_RED);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setCursor(12, by + 5);
  backscreen.print("POWER FAULT !!");
  backscreen.setCursor(12, by + 21);
  backscreen.print(POWER_FAULT_ACTION_TEXT);
  // ★ 地図用フォントと色に戻して抜ける（このファイルの約束）。
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// 高温での充電（power.cpp）。電池の仕様（充電 0〜45°C）を超えている。消せない・点滅させない。
// ★ ミラー中・リプレイ中・デモ中も出す（電源経路の異常と同じ例外。自機が熱いという話）。
// ★ 段は電源経路の異常と共用（settings.h の NOTICE_Y_CHG_HOT）。異常のあいだは出さない
//   （あちらは「すぐ外して」で、こちらより強い）。SW OFF の注意はこちらが出ている間は消える。
static void draw_charge_hot_notice() {
  if (!power_charge_hot_active() || power_fault_active()) return;
  const int bx = 5, by = NOTICE_Y_CHG_HOT, bw = SCREEN_WIDTH - 10, bh = 40;
  begin_notice_box(bx, by, bw, bh, COLOR_RED);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setCursor(12, by + 5);
  backscreen.printf("TOO HOT TO CHARGE %.0fC", power_charge_hot_temp());
  backscreen.setCursor(12, by + 21);
  backscreen.print("UNPLUG USB AND COOL DOWN");
  // ★ 地図用フォントと色に戻して抜ける（このファイルの約束）。
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// SW を OFF にしたまま USB で充電している（v7.1。power.cpp）。満充電にならないことを知らせる。
// ★ 点滅させる（banner_visible）。警報ではなく情報なので、地図を隠し続けない。
// ★ 移動中・ミラー中・リプレイ中・デモ中は出さない（判定は power_sw_off_notice_active()）。
// ★ 段は電源経路の異常と共用（settings.h の NOTICE_Y_CHG_SW_OFF。2 つは同時に出ない）。
// ★ 白地なので COLOR_ORANGE は使わない（明るいオレンジはほぼ見えない）。
static void draw_sw_off_notice() {
  if (!power_sw_off_notice_active()) return;
  const int bx = 5, by = NOTICE_Y_CHG_SW_OFF, bw = SCREEN_WIDTH - 10, bh = 40;
  notice_reserve(by, bh);   // 点滅で消えている相も押さえる
  if (!banner_visible()) return;
  begin_notice_box(bx, by, bw, bh, COLOR_DARKORANGE);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setCursor(12, by + 5);
  backscreen.print("POWER SW IS OFF.");
  backscreen.setCursor(12, by + 21);
  backscreen.print("TURN ON TO CHARGE");
  // ★ 地図用フォントと色に戻して抜ける（このファイルの約束）。
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// 充電の残り時間 [分] を「46m」「1h00」の形にする（充電ポップアップの 1 行目）。
static void fmt_charge_min(char* buf, size_t n, int m) {
  if (m < 0) m = 0;
  if (m < 60) snprintf(buf, n, "%dm", m);
  else        snprintf(buf, n, "%dh%02d", m / 60, m % 60);
}

// USB 充電中かつ地上静止中の充電ポップアップ（充電ダッシュボード）
// メイン画面（地図）の中央に表示し、充電残量、残り時間、90%確実目安、GNSS の速い測位がもつ時間（BT1 の残り）、
// 本体基板の温度と充電してよい温度の範囲（2026-11-22〜）を表示
// 充電ポップアップがいま画面に出ているか。描く条件そのもの（下の draw_charge_popup() もこれを使う）。
// ★ .ino の短押しもこれで見る（2026-11-23）。power_charge_popup_active() だけで見ると、GNSS 断線や送信機 2 台の箱に
//   隠れて見えていないポップアップを短押しで「消した」ことになり、受信のミラー中は USB を抜くまで出なくなっていた。
bool charge_popup_on_screen() {
  if (screen_mode != MODE_MAP) return false;
  // GNSS 断線の箱を最優先（同じ段に重ねない）。★ 判定は箱そのものの条件を使う。ミラー中は自機の GNSS が抜けても
  //   断線の箱は出ないので、以前の `!get_gnss_connection()` ではポップアップだけが理由なく消えていた
  if (gnss_disconnect_warning_shown()) return false;
  if (link_dupsender_box_shown()) return false;   // 送信機 2 台の箱と段が重なる（そちらが大事。上の関数の ★）
  return power_charge_popup_active();
}

static void draw_charge_popup() {
  if (!charge_popup_on_screen()) return;

  const int bx = 6, by = NOTICE_Y_CHG_POPUP, bw = SCREEN_WIDTH - 12, bh = CHG_POPUP_BOX_H;
  const int pct = power_charging_percent();
  const int rem_m = power_charging_remaining_min();
  const int rem_90_m = power_charging_remaining_90_min();
  // ★ FULL は満充電ラッチ（pct が 100 になる）だけで決める。ヘッダー・設定画面のフッターと同じ（BUG-80）
  const bool is_full = (pct >= 100);
  const bool cutoff_confirmed = power_charging_full_cutoff_confirmed();
  const uint16_t box_col = is_full ? COLOR_GREEN : COLOR_BLUE;

  begin_notice_box(bx, by, bw, bh, box_col);

  // ★ 受信のミラー中は地図が機体の画面なので、頭に "RX" を付けて受信機自身の充電だと分かるようにする（2026-11-23〜）
  const char* who = link_mirror_active() ? "RX " : "";

  // 1行目: メイン電池充電残量と残り時間（90%確実目安）
  char l1[40];
  if (is_full) {
    if (cutoff_confirmed) {
      snprintf(l1, sizeof(l1), "%sCHG: FULL (90%%+ Cutoff)", who);
    } else {
      snprintf(l1, sizeof(l1), "%sCHG: FULL (Main 100%%)", who);
    }
  } else {
    // 例: "CHG 71%  1h00 (max 1h33)"。括弧の中は 90% の確かさで終わっている時刻までの残り。
    // ★ 2026-11-08 までは "CHG 5%  Rem:172m (~238m)"（212px）で、箱の内側（217px）に 5px しか余りが無かった。
    //   いまの形の最長は "CHG 71%  1h00 (max 1h33)" の 201px。はみ出すときは括弧を落とす（下）。
    char r[12], r90[12];
    fmt_charge_min(r, sizeof(r), rem_m);
    fmt_charge_min(r90, sizeof(r90), rem_90_m);
    snprintf(l1, sizeof(l1), "%sCHG %d%%  %s (max %s)", who, pct, r, r90);
  }

  // 2行目: GNSS のバックアップ電池（BT1）の残りを、何が起きるかの文で出す（rtc_backup_format）。
  //   例: "Fast GPS if OFF < 36 hours" … いま切っても 36 時間以内に入れ直せば GPS がすぐ位置を出す（72 時間以上は days）。
  // ★ 2026-11-10 までは "USB: 1h23m  RTC: ~1.5d" で、初めての人には RTC も d も何のことか分からなかった。
  //   文にすると USB の通電時間と並べる幅が無いので、通電時間は外した（BT1 の推定は 11/08 から通電時間を使っていない）。
  const char* l2 = power_rtc_backup_status_str();

  backscreen.loadFont(AA_FONT_SMALL);
  // 箱の内側（二重枠の内側）に収まらないときは括弧の中を落とす。数字の桁が増えても枠を突き抜けない。
  if (backscreen.textWidth(l1) > bw - 8 - 3) {
    if (is_full) {
      snprintf(l1, sizeof(l1), "%sCHG: FULL", who);
    } else {
      char r[12];
      fmt_charge_min(r, sizeof(r), rem_m);
      snprintf(l1, sizeof(l1), "%sCHG %d%%  %s", who, pct, r);
    }
  }
  // ★ 行の位置は 4 行目（温度）を足すときに詰めた（2026-11-22。それまでは 5 / 23 / 45）。
  //   箱は大きくできない: 下の段（無信号・送信前チェック、148〜）と上の段（警報ミュート、40〜79）が同時に出る。
  //   AA_FONT_SMALL は 1 行 約 17px なので 16px 送り（draw_notice_2lines() と同じ）、内蔵フォントは 8px で 11px 送り。
  backscreen.setTextColor(box_col, COLOR_WHITE);
  backscreen.setCursor(bx + 8, by + 4);
  backscreen.print(l1);

  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(bx + 8, by + 20);
  backscreen.print(l2);
  backscreen.unloadFont();

  // 3行目: ハードウェア LED 消灯確認案内（補足注記のため標準フォントで横幅に余裕を持たせる）
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.setCursor(bx + 8, by + 39);
  if (cutoff_confirmed) {
    backscreen.print("* Side RED LED should be OFF now");
  } else if (is_full) {
    backscreen.print("* Check side RED LED is OFF");
  } else {
    backscreen.print("* Wait until side RED LED turns off");
  }

  // 4行目: 本体基板の温度（MS5611）と、充電してよい温度の範囲（電池の仕様。参考）。例: "Board 31.2C  (charge 0-45C)"
  // ★ 温度は高温充電の警告（power.cpp の charge_hot_tick()）と同じ get_airdata_temperature()。電池そのものではなく
  //   隣の基板の温度で、充電 IC の熱で少し高めに出る。範囲の数字は settings.h の定数から作る（書き写さない）。
  // ★ 範囲の外は赤。45°C 以上が 30 秒続くとこのポップアップは消えて「TOO HOT TO CHARGE」の箱に替わる
  //   （power_charge_popup_active()）ので、赤が見えるのはその手前の間と、0°C 未満（警告は無い。表示だけ）。
  backscreen.setCursor(bx + 8, by + 50);
  if (get_airdata_ok()) {
    // ★ 色は表示する数字（0.1°C に丸めた値）で決める。生の値で比べると 44.96°C が黒の「45.0C」、
    //   −0.04°C が赤の「-0.0C」になる。+0.0f は −0 を +0 にするため
    const float t = roundf(get_airdata_temperature() * 10.0f) / 10.0f + 0.0f;
    const bool out = (t >= CHARGE_HOT_C || t < CHARGE_COLD_C);
    backscreen.setTextColor(out ? COLOR_RED : COLOR_BLACK, COLOR_WHITE);
    backscreen.printf("Board %.1fC", t);
  } else {
    backscreen.print("Board --C");
  }
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  backscreen.printf("  (charge %.0f-%.0fC)", CHARGE_COLD_C, CHARGE_HOT_C);

  // 地図用フォントと色に戻して抜ける
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// 較正のやり直しの警告（draw_eskf_attitude() の ★ を参照）。無線のアイコンより上に、白い地を敷いて描く。
static void draw_eskf_calib_warning() {
  if (s_eskf_warn_y < 0) return;
  // ★ s_attitude_notice に RDY_CALIB を立てないこと（2026-11-28）。この赤字は 3 秒に 1 秒だけ点滅するので、立てると
  //   NOT READY のポップアップの CALIB もそれに合わせて消えたり出たりした（CALIB だけ欠けているとポップアップごと点滅）。
  //   ポップアップの CALIB は出しっぱなしにする（ユーザー）。ESKF の「Not ready」は点滅しないので、そちらは今までどおり外す。
  const int yw = s_eskf_warn_y;
  s_eskf_warn_y = -1;   // 次のフレームは draw_eskf_attitude() が決め直す
  backscreen.loadFont(AA_FONT_SMALL);
  const int fh = backscreen.fontHeight();
  const char* l1 = "ESKF CALIBRATION REQUIRED!";
  const char* l2 = "OR TURN OFF ESKF ON BOAT";
  backscreen.fillRect(ESKF_LABEL_X - 1, yw - 1, backscreen.textWidth(l1) + 2, fh + 1, COLOR_WHITE);
  backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
  backscreen.setCursor(ESKF_LABEL_X, yw);
  backscreen.print(l1);
  if (s_eskf_warn_boat) {
    const int y2 = yw + fh + ESKF_ROW_GAP;
    backscreen.fillRect(ESKF_LABEL_X - 1, y2 - 1, backscreen.textWidth(l2) + 2, fh + 1, COLOR_WHITE);
    backscreen.setCursor(ESKF_LABEL_X, y2);
    backscreen.print(l2);
  }
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
}

// NAV の上半分の空き段を使う。姿勢の説明は下半分、既存の通知は予約済みの段にある。
// ★ この箱は減光を止めない（map_notice_shown() に数えない。2026-12-01、ユーザー）。止まっているときに出る箱なので、
//   数えると NOT READY の項目が 1 つでも残っている間はずっと減光せず、BATT（電池 50% 未満）のときほど暗くならなかった。
//   減光の間は出さない（DIM MODE の箱と重なるため。戻れば次の描き直しで出る）。
static void draw_readiness_notice() {
  if (screen_mode != MODE_MAP || getReplayMode() || is_demo_active() || !readiness_waiting()) return;
  if (backlight_is_dimmed()) return;
  const bool rx = readiness_receiver();
  const uint16_t missing = readiness_missing() & ~(rx ? 0 : s_attitude_notice);
  bool known = false;
  const uint16_t tx = rx ? readiness_sender_settings(known) : 0;
  if (!missing && (!rx || (known && !tx))) return;
  char items[80];
  char second_line[40];
  char* second = nullptr;
  if (rx) {
    char reasons[32];
    readiness_format_missing(missing, reasons, sizeof reasons);
    snprintf(items, sizeof items, "RX: %s", missing ? reasons : "OK");
    readiness_format_missing(tx, reasons, sizeof reasons);
    snprintf(second_line, sizeof second_line, "TX CFG: %s", !known ? "WAIT" : tx ? reasons : "OK");
    second = second_line;
  } else {
    readiness_format_missing(missing, items, sizeof items);
    // 内蔵フォントは 6px/文字。35 文字を超えたら項目名の境で折り返す。
    if (strlen(items) > 35) {
      second = items + 35;
      while (*second != ' ') --second;
      *second++ = 0;
    }
  }
  const int h = second ? 43 : 33;
  for (int y = 44; y + h <= 150; y += 2) {
    if (!notice_free(y, h)) continue;
    begin_notice_box(8, y, SCREEN_WIDTH - 16, h, COLOR_RED);
    s_res_quiet_n++;   // 減光を止めない箱（この関数の頭）
    backscreen.loadFont(AA_FONT_SMALL);
    backscreen.setTextSize(1);
    backscreen.setCursor(14, y + 3);
    backscreen.print(rx && !missing && !known ? "CHECKING TX" : "NOT READY");
    backscreen.unloadFont();
    backscreen.setCursor(14, y + 21);
    backscreen.print(items);
    if (second) {
      backscreen.setCursor(14, y + 31);
      backscreen.print(second);
    }
    backscreen.loadFont(AA_FONT_SMALL);
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    break;
  }
}

void push_backscreen(){
  TIMING_START(push_bs);
  draw_link_overlay();
  draw_steer_overlay();            // 無線情報（船アイコン等）より上。VSI や通知の箱よりは下
  draw_course_warning_box();       // 旋回指示の弧より上（文字が隠れないように）。段の予約は draw_course_warning() 済み
  // vario_inhibit は自機のバリオ禁止。受信ミラー中（link_mirror_active()）は送信機の V/S を表示する。
  // ★ バリオの音量（vario_volume）は見ない。音量 0 は「鳴らさない」だけで、VSI は出す（2026-11-26、ユーザー）。
  // ★ VSI は右端 5px（x=VSI_X..239）に 40Hz で直接 push されるため、旋回アーク等がはみ出ても
  //   チラつかないよう draw_steer_overlay() の後に合成する（通知の箱より前）。
  if (!vario_inhibit || link_mirror_active()) {
    draw_vsi();
    vsi_sprite.pushToSprite(&backscreen, VSI_X, 0);  // Sprite→Sprite 合成
  }
  draw_eskf_calib_warning();       // 無線のアイコンより上（BUG-87）。下の通知の箱よりは下
  draw_gnss_disconnect_warning();  // 最上位レイヤー。上の draw_link_overlay() より後に描く
  draw_warn_mute_banner();         // 同じく最上位。GNSS 警告の下に並ぶ
  draw_power_fault_warning();      // 一番上。地図の下端に出す
  draw_charge_hot_notice();        // 電源経路の異常と同じ段（同時には出ない）
  draw_sw_off_notice();            // 同じ段（上の 2 つが出ている間は出ない）
  draw_charge_popup();             // USB 充電・地上静止時の充電ダッシュボードポップアップ
  draw_nomapdata();                // GNSS の状態の箱。**最後に**描き、上の箱と重ならない段を探して置く
  draw_readiness_notice();
  s_attitude_notice = 0;
  backscreen.pushSprite(0, 50);
  // 通知の箱の一覧を閉じる（map_notice_shown() 用に数だけ残す）。次のフレームは空から数える。
  s_notice_last_n  = (s_res_n > s_res_quiet_n) ? (uint8_t)(s_res_n - s_res_quiet_n) : 0;
  s_notice_last_ms = millis();
  s_res_n = 0;
  s_res_quiet_n = 0;
  TIMING_END(ts_push_backscreen, push_bs);
}

// backscreen の最上部に小さなテキスト（GS・m/s・TT ラベル）を描画する。
// trackwarning_until が有効な間は「TT」ラベルを赤/黒で点滅させてコース警告を示す。
// TT = True Track。機体に磁気コンパスを載せない方針になったので、表示は全て真方位。
// 画面に出す真方位の 3 桁表示値。ヘッダーと地図内で必ず同じ値になるよう
// 1 か所に集約する（以前ヘッダーは切り捨て、地図内は四捨五入で 1 度ずれていた）。
// 四捨五入した上で 0〜359 に丸め込む（359.7 度 → 360 ではなく 000）。
static int truetrack_display_deg() {
  return ((int)lroundf(get_gnss_truetrack()) % 360 + 360) % 360;
}

// 推定 IAS* を出しているときのラベルの行（地図の上端・右）。青い小箱「IAS*」（IAS の上に平均バー）と、その左に平均迎角「ᾱ」を並べる。
// ★ ヘッダー右枠の左を大きな「~」（推定）にしたので、こちらは平均バー付きの「IAS*」で「平均かつ推定」であることを示す。
//   平均バーは「IAS」の上だけ（* の上には引かない）。
// ★ 画面の名前は IAS*（* = 35 °C 相当）。V0・K を 35 °C の空気で決めたので、中身は TAS ではなく IAS に近い（docs/pons_tas.md §1.1）。
// ★ 置けるのはこの行だけ。すぐ下（右端の y = 15〜50）は右旋回の角速度表示が使う。
//   中央の「TT 123」と重なる場合は平均迎角を省く（left_limit = TT の右端）。
// 意図して直さない（2026-11-14 の監査）: 右旋回の draw_degpersec() の枠（y=15〜）と 1〜2px 重なりうる（見た目だけ）
static uint16_t ias_box_color(IasHdr h, float mps) {
  return (h == HDR_IAS_CLAMP || h == HDR_IAS_UNAVAILABLE || isnan(mps)) ? COLOR_GRAY : COLOR_BLUE;
}

static void draw_ias_label_row(IasHdr h, int left_limit) {
  const uint16_t box = ias_box_color(h, ias_header_value());
  const int fh = backscreen.fontHeight();
  const int tw = backscreen.textWidth("IAS*");
  const int bw = tw + 6;
  const int bx = SCREEN_WIDTH - bw;
  // y=0 余白 / y=1..2 平均バー / y=3 から文字（下端は fh+2）
  backscreen.fillRect(bx, 0, bw, fh + 2, box);
  backscreen.setTextColor(COLOR_WHITE, box);
  backscreen.drawString("IAS*", bx + 3, 3);
  backscreen.fillRect(bx + 3, 1, backscreen.textWidth("IAS"), 2, COLOR_WHITE);
  float alpha;
  if (ias_header_alpha_avg(alpha)) {
    char buf[12];
    if (fabsf(alpha) < 9.95f) snprintf(buf, sizeof(buf), "%+.1f", alpha);
    else                      snprintf(buf, sizeof(buf), "%+.0f", alpha);
    const int w = AVERAGE_ALPHA_LABEL_WIDTH + backscreen.textWidth(buf);
    const int x = bx - 3 - w;
    if (x >= left_limit + 3) {
      backscreen.setTextColor(COLOR_BLACK, TFT_WHITE);
      draw_average_alpha_label(x, 2, COLOR_BLACK);
      backscreen.drawString(buf, x + AVERAGE_ALPHA_LABEL_WIDTH, 3);
      const EskfGnssState gst = eskf_display_gnss_state();
      if (gst != EGS_OK)
        strike_through(backscreen, x, 3 + fh / 2, w,
                       gst == EGS_YAW_ALIGN ? COLOR_YELLOW : COLOR_ORANGE);
    }
  }
  backscreen.setTextColor(TFT_BLACK, TFT_WHITE);
}

void draw_gs_track(){
  backscreen.setTextWrap(false);
  // ヘッダー右の大きい枠が何を出しているかに合わせてラベルを変える。
  // 同じ位置に別の量が出るので、ラベル無しでは機体間で取り違える危険がある。
  // 推定 IAS* のときのラベル（青い小箱）は、中央の TT の幅が分かってから下で描く。
  const IasHdr hdr = ias_header();
  const bool hdr_pitch = (hdr != HDR_TT);
  const bool hdr_ias   = ias_hdr_is_ias(hdr);
  // コース警報の点滅はトラック表示のときだけ（ピッチ表示中は無関係なので点滅させない）
  if (hdr == HDR_ALPHA) {
    draw_average_alpha_label(SCREEN_WIDTH - 61, 1, COLOR_BLACK);
  } else if (hdr == HDR_PAVG) {
    draw_average_pitch_label(SCREEN_WIDTH - 60, 1, COLOR_BLACK);
  } else if (!hdr_ias) {
    const bool warn = trackwarning_until > millis() && blink_1s();
    backscreen.setTextColor(warn ? COLOR_RED : COLOR_BLACK, TFT_WHITE);
    backscreen.drawString("TT", SCREEN_WIDTH - 40, 1);
  }
  // hdr_ias 時は上の分岐を通らないため、直前の描画の色を引き継がないよう明示する
  backscreen.setTextColor(TFT_BLACK, TFT_WHITE);
  backscreen.drawString("GS", 1, 1);

  // "m/s" はヘッダーへ縦書き("m p s")で移動した（draw_header 参照）。
  // 空いた画面中央上部に真方位を出す。ヘッダーがピッチを出しているときだけで、
  // ヘッダーが真方位のときは重複するので出さない。
  // NORTHUP でも出す（地図が回らないぶん数値の方位が要るため）。
  // 数値は NM_FONT_MEDIUM。ただし Arial_Black22 は数字と +-. しか持たないので、
  // ラベル "TT" は AA_FONT_SMALL のまま描いて数字だけ大きくする。
  int tt_right = SCREEN_WIDTH / 2;   // 中央の「TT 123」の右端（推定 IAS* のラベルがぶつからないように）
  if (hdr_pitch) {
    backscreen.setTextColor(TFT_BLACK, TFT_WHITE);
    const int lw = backscreen.textWidth("TT");
    const int lh = backscreen.fontHeight();
    char buf[8];
    snprintf(buf, sizeof(buf), "%03d", truetrack_display_deg());
    backscreen.loadFont(NM_FONT_MEDIUM);
    const int nw = backscreen.textWidth(buf);
    const int nh = backscreen.fontHeight();
    const int x0 = (SCREEN_WIDTH - (lw + 4 + nw)) / 2;   // ラベル＋数値で中央寄せ
    tt_right = x0 + lw + 4 + nw;
    backscreen.setCursor(x0 + lw + 4, 1);
    backscreen.print(buf);
    backscreen.loadFont(AA_FONT_SMALL);
    backscreen.setCursor(x0, 1 + (nh - lh) / 2);         // ラベルは数値の高さの中央
    backscreen.print("TT");
    // ★ GNSS が無いときは真方位も無効なので赤線で「読むな」と示す。
    //   ヘッダーが真方位を出しているときは draw_header() 側の赤線が
    //   （幅 SCREEN_WIDTH-10 で）対地速度ごと消してくれるが、ヘッダーが
    //   ピッチを出している間は真方位がここにしか無く、そちらの赤線は
    //   対地速度の側までしか伸びていない。**0.983 までこの TT だけ
    //   線が引かれず、GNSS が死んでいても方位が生きて見えていた。**
    //   太さ 4px はヘッダーの赤線と揃える（同じ意味＝この値は無効）。
    if (gnss_speed_track_invalid()) {
      for (int i = 0; i < 4; i++)
        backscreen.drawFastHLine(x0, 1 + nh / 2 - 2 + i, lw + 4 + nw, COLOR_RED);
    }
  }
  if (hdr_ias) draw_ias_label_row(hdr, tt_right);


  // sAcc（速度精度）は GS のすぐ右。下に置くと旋回角速度(deg/s)の表示と重なるため。
  // 常時見るものではないので内蔵フォントの最小サイズ(8px)で控えめに出す。
  {
    // 幅と高さは AA_FONT_SMALL が読み込まれているうちに取る（unloadFont の後だと
    // 内蔵フォントの値になってしまい、中央合わせが効かない）。
    const int gsw = backscreen.textWidth("GS");
    const int gsh = backscreen.fontHeight();
    float sacc_mps = 0.0f;
    const char* sacc_note;
    const bool  sacc_ok = gnss_sacc_shown(sacc_mps, sacc_note);
    backscreen.unloadFont();
    backscreen.setTextSize(1);
    // 背景は塗らない（1引数の setTextColor）。地図の上に白い箱が出ないようにする。
    // ★ ミラー中は機体の sAcc（電波で届いた値）。受信機自身の sAcc を出してはいけない。隣の GS は機体の値なので、
    //   機体の測位品質に見える（gnss_sacc_shown()）。届くまでとリプレイ中は「--」。
    const uint16_t sacc_col = !sacc_ok ? COLOR_GRAY
                            : (sacc_mps < 0.3f) ? COLOR_GREEN
                            : (sacc_mps < 3.0f) ? COLOR_ORANGE : COLOR_RED;
    char sbuf[16];
    if (!sacc_ok) snprintf(sbuf, sizeof(sbuf), "sAcc --");
    else          snprintf(sbuf, sizeof(sbuf), "sAcc%.2f", sacc_mps);
    const int sx = 1 + gsw + 4;
    // GS(AA_FONT_SMALL) の行の高さの中央に合わせる
    const int sy = 1 + (gsh - 8) / 2;
    // sAcc が 0.3 m/s 以上のときは白地＋色枠で囲んで地図上でも目立つようにする
    if (sacc_ok && sacc_mps >= 0.3f) {
      const int bx = sx - 2;
      const int by = (sy >= 2) ? (sy - 2) : 0;
      const int bw = backscreen.textWidth(sbuf) + 3;
      const int bh = 11;
      backscreen.fillRect(bx, by, bw, bh, COLOR_WHITE);
      backscreen.drawRect(bx, by, bw, bh, sacc_col);
    }
    backscreen.setTextColor(sacc_col);
    backscreen.setCursor(sx, sy);
    backscreen.print(sbuf);
    backscreen.setTextColor(TFT_BLACK, TFT_WHITE);
    backscreen.loadFont(AA_FONT_SMALL);   // 呼び出し側は地図用フォントを期待している
  }
}






// ===== バッテリー監視変数 =====
unsigned long last_maxadr_time = 0;           // max_adreading が最後に更新された時刻
int max_adreading = 0;                        // 下の adr_peak の整数ミラー（ログ用）

// バッテリー入力電圧を読み取って返す（単位: V、上限 4.3V）。
// **ピーク追跡**でノイズを除去する。音声再生や TFT 書き込みで一瞬下がるのは負荷の
// 影響で、電池そのものの電圧ではないため:
//   - 急激な低下（200 カウント以上）は即追従（USB が外れた瞬間）
//   - 上昇も即追従（= 直近のピーク ≒ 無負荷の電圧）
//   - 下降は BATTERY_PEAK_HOLD_MS 経ってから、BATTERY_DECAY_TAU_MS を時定数に
//     ゆっくり（係数は**経過時間から**作る。理由は settings.h 側に書いてある）
// ★ 追跡の実体は **float**。整数で持つと下降の 1 ステップが切り捨てで 0 になり、
//   **いつまでも下がらない**。
float get_input_voltage(){
  static float    adr_peak  = 0.0f;
  static uint32_t last_call_ms = 0;
  const int      adreading = analogRead(BATTERY_PIN);
  const uint32_t now       = millis();

  if (adr_peak <= 0.0f) adr_peak = adreading;              // 初回
  // 前回**呼ばれてから**の経過。1 秒間に何回呼ばれても合計は 1 秒なので、
  // 呼び出し元の数（12 箇所ある）で時定数が変わらない。
  const uint32_t dt = (last_call_ms == 0) ? 0 : (now - last_call_ms);
  last_call_ms = now;

  // ★ USB を抜いた直後は、下がる側もすぐ追う（BATTERY_UNPLUG_FOLLOW_MS の間）。
  //   充電中の BATPWR は充電電流のぶんセル電圧より高く（実測で約 112mV。settings.h の CHG_CC_DROP_V）、
  //   そのピークを 3 秒保持＋時定数 20 秒で下げていたので、抜いた瞬間に残量が 52% → 71% へ跳ね、
  //   30 秒かけて戻っていた。下の「200 カウント」の判定は SW OFF 用で、この段差（数十カウント）は拾えない。
  //   上がる側は追わない（負荷で一瞬下がった値が、そのまま表示に出ないように）。
  static bool     prev_usb       = false;
  static uint32_t usb_removed_ms = 0;
  const bool usb = usb_power_present();
  if (prev_usb && !usb) usb_removed_ms = now ? now : 1;
  prev_usb = usb;
  const bool just_unplugged = usb_removed_ms != 0 && (now - usb_removed_ms) < BATTERY_UNPLUG_FOLLOW_MS;

  if (adreading < adr_peak - 200 ||       // 急激に低下 = SW OFF などで電池が切り離された（0.4V 相当）
      (just_unplugged && adreading < adr_peak)) {
    adr_peak = adreading;
    last_maxadr_time = now;
  } else if (adreading > adr_peak) {      // ピークは即追従（無負荷のときの電圧）
    DEBUG_P(20250508,"bat");
    DEBUG_PLN(20250508,BATTERY_MULTIPLYER(adr_peak));
    adr_peak = adreading;
    last_maxadr_time = now;
  } else if (now - last_maxadr_time > BATTERY_PEAK_HOLD_MS) {
    float k = (float)dt / (float)BATTERY_DECAY_TAU_MS;   // 1 次 IIR の係数
    if (k > 1.0f) k = 1.0f;               // 久しぶりに呼ばれても飛び越えない
    adr_peak += (adreading - adr_peak) * k;
  }
  max_adreading = (int)(adr_peak + 0.5f);
  return min(BATTERY_MULTIPLYER(adr_peak),4.3);
}

// リプレイ中で、CSV に電圧列（RHAVE_VOLT）がある間だけ true。
// 電圧をリプレイ値に差し替えてよいかの判定に使う。
bool replay_voltage_active() {
  return replay_has_value(RHAVE_VOLT);
}

// 画面に出すバッテリー電圧 [V]。
// リプレイ中に CSV の電圧列があればその値を返す（「そのとき画面に何が出ていたか」の再現）。
// それ以外は実測値。
// ※ リプレイ中でも get_input_voltage() は必ず呼ぶこと。ピーク追跡（max_adreading）を
//   止めると、リプレイを抜けた直後に古いピークのままの電圧が出るため。
float get_display_voltage() {
  float real_voltage = get_input_voltage();
  return replay_voltage_active() ? replay_get_voltage() : real_voltage;
}

// 旋回角速度（deg/s）を backscreen の左端または右端に表示する。
// - 0.5 deg/s 未満は非表示。
// - 正（右旋回）: 右端に表示。負（左旋回）: 左端に表示。
// - GNSS 速度 NAV_MIN_GS_MPS（2.0 m/s）を超えるとき色分け: 1 deg/s 超=緑（適切な右旋回）、-1 deg/s 未満=青（左旋回）。
// - 3 deg/s 超: 背景を塗りつぶして強調（背景色 = 旋回方向色）。
// - 4 deg/s 超: さらに赤枠で警告強調。
void draw_degpersec(double degpersecond){
  if(abs(degpersecond) < 0.5)
    return;
  backscreen.loadFont(AA_FONT_SMALL);  // Must load the font first
  int col = COLOR_GRAY;
  if(get_gnss_mps() > NAV_MIN_GS_MPS){
    if (degpersecond > 1.0)
      col = COLOR_GREEN;
    if (degpersecond < -1.0)
      col = COLOR_BLUE;
    if(abs(degpersecond) > 3.0){
      backscreen.setTextColor(COLOR_WHITE,col);
      if(degpersecond < 0)
        backscreen.fillRect(0, 15, 48, 35, col);
      else
        backscreen.fillRect(SCREEN_WIDTH-48, 15, 48, 35, col);
      
      if(abs(degpersecond) > 4.0){
        if(degpersecond > 0){
          backscreen.drawRect(SCREEN_WIDTH-48, 15, 48, 35, COLOR_RED);
          backscreen.drawRect(SCREEN_WIDTH-47, 16, 46, 33, COLOR_RED);
        }else{
          backscreen.drawRect(0, 15, 48, 35, COLOR_RED);
          backscreen.drawRect(1, 16, 46, 33, COLOR_RED);
        }
      }
    }else{
      backscreen.setTextColor(col);
    }
  }else{
    backscreen.setTextColor(col);
  }
  int posx;
  if(degpersecond > 0)
    posx = SCREEN_WIDTH - 45;
  else
    posx = 5;
  backscreen.setTextWrap(false);
  backscreen.setCursor(posx, 17);
  backscreen.printf("%+.1f",degpersecond);
  backscreen.setCursor(posx - 2, 31);
  backscreen.print("deg/s");
}


// ヘッダー右の大きい枠が真方位以外（平均ピッチか推定 IAS*）を出しているか。
// 出しているときは真方位が地図の中央上部へ移る。何を出すかは ias.cpp が決める
// （設定・地上と飛行中・供給元。ここに条件を書き写さないこと）。
static bool header_shows_pitch() {
  return ias_header() != HDR_TT;
}

// ヘッダーの平均迎角と、旧 CSV に記録された平均ピッチ。
static float header_pitch_value(IasHdr hdr) {
  float a;
  const bool have = hdr == HDR_ALPHA ? ias_header_alpha_avg(a) : ias_pitch_avg(a);
  return have ? a : NAN;
}

// ヘッダー右に平均ピッチを描く。
// NM_FONT_LARGE(Arial_Black56) は数字と小数点しか持っておらず、符号を出せない。
// また字送りが 数字37px / 点19px / プラス38px(22ptからの換算) で、
// "+3.5" を字形だけで組むと 131px となり枠(111px)に入らない。
// そこで符号と小数点だけ塗り矩形で描き、数字だけフォントに任せる。
//   符号25 + 数字37 + 点10 + 数字37 = 109px（枠 111px をほぼ使い切る）
// 絶対値が 10 度以上なら小数を落として "±dd"（25+37+37 = 99px）にする。
// 符号の枠を 18→25px に広げて横棒を長くしてある。プラスとマイナスは横棒の有無だけで
// 見分けるので、棒が短いと遠目に区別できない。
static void draw_header_pitch(int x, float deg, uint16_t col) {
  const int SIGN_W = 25, DIGIT_W = 37, DOT_W = 10;
  const int ytop = 3;               // 数字の描画開始 y（従来の方位表示と同じ）
  if (isnan(deg)) {
    header_footer.fillRect(x + 35, ytop + 18, 24, 6, COLOR_GRAY);
    header_footer.fillRect(x + 71, ytop + 18, 24, 6, COLOR_GRAY);
    return;
  }
  const bool neg = (deg < 0.0f);
  float a = fabsf(deg);
  if (a > 99.9f) a = 99.9f;

  // 符号。マイナスは横棒、プラスは十字。数字の高さの中央に合わせる。
  const int bar_w = 21, bar_t = 7, cx = x + SIGN_W / 2, cy = ytop + 21;
  header_footer.fillRect(cx - bar_w/2, cy - bar_t/2, bar_w, bar_t, col);
  if (!neg) header_footer.fillRect(cx - bar_t/2, cy - bar_w/2, bar_t, bar_w, col);
  x += SIGN_W;

  header_footer.setCursor(x, ytop);
  // ★ **10 倍して丸めてから桁を分ける**（draw_header_ias() と同じ）。2026-11-10 までは整数部を切り捨てて
  //   から小数を丸め、繰り上がりを 9 で止めていたので、x.95〜x.99 がすべて x.9 になっていた
  //   （3.97 → 3.9、9.96 → 9.9。正しくは 4.0・10）。
  const long tenths = lroundf(a * 10.0f);
  if (tenths < 100) {
    header_footer.printf("%d", (int)(tenths / 10));
    x += DIGIT_W;
    header_footer.fillRect(x + 2, ytop + 36, 6, 6, col);   // 小数点
    x += DOT_W;
    header_footer.setCursor(x, ytop);
    header_footer.printf("%d", (int)(tenths % 10));
  } else {
    header_footer.printf("%02d", (int)lroundf(a));
  }
}

// ヘッダー右の大きい枠に推定 IAS* を描く（C 案。docs/pons_tas.md §4.3）。
// ★ 青は字の色ではなく**塗り**に使う。日なたで色が薄れても明暗の塊として残り、左の対地速度（白地に黒字）と
//   形で見分けられる（色の見え方の個人差にも効く）。枠の左 25px（平均ピッチなら符号の場所）に太い白の
//   「~」（約・チルダ）を置き、ひと目で「~7.8＝実測ではなく推定値」と読めるようにする（下の小箱は平均バー付きの「IAS*」）。
//   地上（HDR_IAS_GROUND）は数字を出したまま横線で消し、「GROUND」の札を載せる（header_strike()）。上下限に張り付いたら
//   （HDR_IAS_CLAMP）箱を灰色にする。欠測は灰色の箱に横棒 2 本。
//   幅は平均ピッチと同じ組み方: 記号 25 + 数字 37 + 点 10 + 数字 37 = 109px。10m/s 以上は小数を落とす。
//   mps が NaN のときは数字の代わりに横棒 2 本（平均ピッチ未確定時のプレビュー用）。
void draw_header_ias(int x, IasHdr h, float mps) {
  const int LABEL_W = 25, DIGIT_W = 37, DOT_W = 10;
  const int ytop = 3;
  const uint16_t box = ias_box_color(h, mps);
  header_footer.fillRect(x + 1, 0, SCREEN_WIDTH - x - 1, HEADERFOOTER_HEIGHT - 1, box);

  // 推定を示す大きな「~」（チルダ）。平均ピッチの + / - と同じ位置・高さ中央（ytop + 21）に置く。
  {
    const float x0 = (float)(x + 4), x1 = (float)(x + LABEL_W - 4);
    const float cy = (float)(ytop + 21), amp = 4.0f;
    const int SEG = 8;
    float px = x0, py = cy;
    for (int i = 1; i <= SEG; i++) {
      const float t = (float)i / (float)SEG;
      const float nx = x0 + (x1 - x0) * t;
      const float ny = cy - amp * sinf(2.0f * (float)M_PI * t);
      header_footer.drawWideLine(px, py, nx, ny, 4.5f, COLOR_WHITE);
      px = nx; py = ny;
    }
  }
  x += LABEL_W;

  if (h == HDR_IAS_UNAVAILABLE || isnan(mps)) {
    header_footer.fillRect(x + 10, ytop + 18, 24, 6, COLOR_WHITE);
    header_footer.fillRect(x + 46, ytop + 18, 24, 6, COLOR_WHITE);
  } else {
    header_footer.loadFont(NM_FONT_LARGE);
    // ★ 背景を塗る指定（第 3 引数 true）にしないこと。箱はもう塗ってあるので要らないうえ、
    //   header_footer はフッターと共用で、TFT_eSPI の setTextColor(色) は 1 引数だと「背景を塗る」を戻さない。
    //   2026-11-07 に true にしていたら、フッターの文字（TC・km・10K INTO・目的地名）が全部ベタ塗りの箱になった。
    header_footer.setTextColor(COLOR_WHITE, box);

    long tenths = lroundf(mps * 10.0f);
    if (tenths < 0) tenths = 0;
    header_footer.setCursor(x, ytop);
    if (tenths < 100) {
      header_footer.printf("%ld", tenths / 10);
      header_footer.fillRect(x + DIGIT_W + 2, ytop + 36, 6, 6, COLOR_WHITE);   // 小数点
      header_footer.setCursor(x + DIGIT_W + DOT_W, ytop);
      header_footer.printf("%ld", tenths % 10);
    } else {
      long whole = lroundf(mps);
      if (whole > 99) whole = 99;
      header_footer.printf("%02ld", whole);
    }
  }

  // 地上の横線は header_strike()（較正・GNSS の線と 1 つにまとめて、どれを出すかを決める）。
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);   // 文字の色を既定へ戻す（上の ★）
}

// 大きい枠の数字（平均ピッチ・推定 IAS*）に引く横線の種類。**1 つだけ選ぶ**（強い順に並べてある）。
//   CALIB   … 赤 4px「CALIBRATE」。較正のやり直しが必要（数字そのものが信用できない）
//   NO_GNSS … 橙 2px「NO GNSS」。GNSS 速度が来ていない（元のピッチが不正確なので平均ピッチも不正確）
//   YAW_ALIGN … 黄 2px「YAW ALIGN」。GNSS は来ているが向きが決まっていない（動き出せば直る。2026-11-13〜）
//   GROUND  … 白 4px「GROUND」。推定 IAS* を選んでいて地上（対気速度ではない。毎回の、正常な状態）。
//             札は対地速度 IAS_AIR_GS_MPS（2m/s）以上ですぐ外し、線は 10 秒続いてから外す（ias_leaving_ground()。2026-11-14〜）
//             札を外したあとは線が外れるまで「WAIT 5s」の残り秒数を出す（ias_ground_wait_sec()。2026-11-22〜）
// ★ 2026-11-11 までは地上の白線の上に赤・橙を重ねて引いていて、地上で GNSS を待っている間は
//   白と橙の混ざった線になっていた。札は 1 枚しか載らないので、どれか 1 つにする。
//   地上より GNSS を先にするのは、Pavg の箱（地上の線が無い）と同じ札になるようにするため。
// 条件は地図上の赤字警告・P / R 行の橙の線と同じ関数（供給元 3 系統を見る。リプレイ中は赤も橙も出さない /
// ミラー中は送信機の状態。この数字自身がミラー中は送信機の値なので、取り消し線も送信機の状態で引く）。
enum HdrStrike : uint8_t { HSTRIKE_NONE, HSTRIKE_GROUND, HSTRIKE_YAW_ALIGN, HSTRIKE_NO_GNSS, HSTRIKE_CALIB };
static HdrStrike header_strike_kind(IasHdr h) {
  if (eskf_display_needs_apply()) return HSTRIKE_CALIB;
  const EskfGnssState g = eskf_display_gnss_state();
  if (g == EGS_NO_GNSS)           return HSTRIKE_NO_GNSS;
  if (g == EGS_YAW_ALIGN)         return HSTRIKE_YAW_ALIGN;   // 地上より先（向き待ちを知らせる。機体と受信機で同じ札）
  if (h == HDR_IAS_GROUND)        return HSTRIKE_GROUND;
  return HSTRIKE_NONE;
}

// ライブ配信の判断の行（LN）に載せる、地図画面の判断（display_tft.h の LiveScreen の説明。2026-11-23〜）。描かない。
// ★ どれも上と下の描く関数と**同じ関数**で答える（条件を書き写さない）。ヒステリシスを持つ eskf_yaw_reliable() /
//   eskf_yaw_high_confidence() は、描いた直後に同じ入力でもう一度呼んでも答えは変わらない（held を同じ式で決め直すだけ）。
// ★ 地図画面の描き方に判断を足したら、ここにも足す（Re:PONS の tools/repons/live_screen.js が描くのに使う）。
void live_collect_screen(LiveScreen &s) {
  uint16_t f = 0;
  if (eskf_display_enabled())     f |= LIVESCR_ESKF_EN;
  if (eskf_yaw_reliable())        f |= LIVESCR_YAW_REL;
  if (eskf_yaw_high_confidence()) f |= LIVESCR_YAW_HC;
  if (eskf_display_needs_apply()) f |= LIVESCR_NEEDS_APPLY;
  if (ground_warn_shown(false))   f |= LIVESCR_GROUND_ROLL;
  if (ground_warn_shown(true))    f |= LIVESCR_GROUND_PITCH;
  if (gnss_speed_track_invalid()) f |= LIVESCR_GST_INVALID;
  if (vario_source_ok())          f |= LIVESCR_VARIO_OK;
  // GNSS の状態の箱（draw_nomapdata() と同じ分かれ道）
  const bool scanning = gnss_shown_no_fix();
  if (scanning) f |= LIVESCR_SCANNING;
  else if (get_gnss_numsat() == 0 && !is_demo_active()) f |= LIVESCR_WEAK;
  // フッターの TC・距離（draw_footer() の nav_valid）と目的地の線（.ino の地図の描き直し）
  if (get_gnss_fix() || is_demo_active()) f |= LIVESCR_NAV_VALID;
  // 風の矢印（draw_eskf_attitude() の has_wind と同じ分かれ道）
  {
    float ws = 0.0f, wd = 0.0f;
    bool w;
    if (is_demo_active())                 w = attitude_get_wind_enabled() && demo_wind(ws, wd);
    else if (!eskf_yaw_high_confidence()) w = false;
    else if (link_mirror_active())        w = link_get_wind(ws, wd);
    else if (getReplayMode())             w = get_replay_wind(ws, wd);
    else                                  w = attitude_get_wind_enabled() && attitude_get_wind(ws, wd);
    if (w) f |= LIVESCR_WIND;
  }
  if (ias_leaving_ground()) f |= LIVESCR_LEAVING;
  s.flags = f;
  const IasHdr h = ias_header();
  s.hdr    = (uint8_t)h;
  s.strike = (uint8_t)header_strike_kind(h);
  s.wait   = (uint8_t)ias_ground_wait_sec();
  s.egs    = (uint8_t)eskf_display_gnss_state();
  // 自機の印（.ino の地図の描き直しの分かれ道と同じ）
  if (!get_gnss_fix() && !is_demo_active() && !getReplayMode()) s.marker = 0;
  else if (!is_demo_active() && !getReplayMode() &&
           (!get_gnss_fixok() || get_gnss_hacc_mm() / 1000.0f >= HACC_THRESHOLD_M)) s.marker = 1;
  else s.marker = 2;
  s.deadband = vario_deadband_mps();
}

// 横線の上に載せる理由の札（2026-11-11）。
// ★ 線だけでは、利用者に**なぜ消されているのか**が分からなかった（白・橙・赤の 3 種類があり、
//   色の意味は説明書にしか無い）。本体に日本語のフォントは無いので英語の 1 語にする
//   （GNSS・CALIB は本番前チェックの項目名と同じ言葉）。
// ★ 札は数字の真ん中を隠す。それでも載せるのは、線が出るのはほとんど地上（白）か、地上で較正し直すとき（赤）で、
//   数字を読む必要が無いから。飛行中に出るのは GNSS を失ったとき（橙）くらいで、そのときの数字は参考でしかない。
// 置き場所は数字の範囲 [l, r) の中央。高さは線（y = 22〜25）と中心をそろえる。範囲より広い札は右端にそろえ、
// 左へは 3px まではみ出してよい（大きい枠の、縦書きの「T A S」・平均ピッチの符号と数字の間のすき間）。
// 一番長い「CALIBRATE」は札の幅 87px（x = 153〜239）。平均ピッチの符号・「T A S」（x ≦ 151）にはかからない。
// 対地速度の赤線（draw_header() の下）にも同じ札を載せる。
static void header_strike_tag(int l, int r, const char* word, uint16_t fill, uint16_t ink, uint16_t edge) {
  header_footer.loadFont(AA_FONT_SMALL);
  const int w = header_footer.textWidth(word) + 6, h = 16, y = 16;
  int x = (l + r - w) / 2;
  if (x + w > r) x = r - w;
  if (x < l - 3) x = l - 3;
  // 縁。白い札は白い数字に溶けるので、箱の色で 2px 囲って切り離す（地上の白線の縁と同じ考え方）
  if (edge != fill) header_footer.fillRect(x - 2, y - 2, w + 4, h + 4, edge);
  header_footer.fillRect(x, y, w, h, fill);
  header_footer.setTextColor(ink, fill);
  header_footer.setCursor(x + 3, y + 1);   // 大文字（高さ 11px）が y = 18〜28、線の中心とそろう
  header_footer.print(word);
  header_footer.loadFont(NM_FONT_LARGE);
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);   // draw_header_ias() の ★ と同じ（背景を塗る指定にしない）
}

// 大きい枠の数字（平均ピッチ・推定 IAS*）を「読むな」と消す線と、その理由の札。推定 IAS* も平均ピッチの換算なので同じ条件。
static void header_strike(int mtvx, IasHdr h) {
  switch (header_strike_kind(h)) {
    case HSTRIKE_CALIB:
      // ★ 位置と太さは下の「GNSS が無くて速度・方位が無効」の赤線と同じ流儀
      //   （同じ意味＝この値は無効、を同じ見た目で表す）。
      for (int i = 0; i < 4; i++)
        header_footer.drawFastHLine(mtvx + 2, 22 + i, 111 - 4, COLOR_RED);
      header_strike_tag(mtvx + 25, SCREEN_WIDTH, "CALIBRATE", COLOR_RED, COLOR_WHITE, COLOR_RED);
      break;
    case HSTRIKE_NO_GNSS:
      // ★ **較正要の赤 4px より細い橙 2px** にして段を分ける。赤＝値が無効、橙＝精度が落ちている。
      strike_through(header_footer, mtvx + 2, 23, 111 - 4, COLOR_ORANGE);
      header_strike_tag(mtvx + 25, SCREEN_WIDTH, "NO GNSS", COLOR_ORANGE, COLOR_BLACK, COLOR_ORANGE);
      break;
    case HSTRIKE_YAW_ALIGN:
      // 向き待ち（2026-11-13）。黄の 2px と黄の札。故障ではないので橙・赤と分ける。黒い縁で白い数字・白地からも切り離す
      strike_through(header_footer, mtvx + 2, 23, 111 - 4, COLOR_YELLOW);
      header_strike_tag(mtvx + 25, SCREEN_WIDTH, "YAW ALIGN", COLOR_YELLOW, COLOR_BLACK, COLOR_BLACK);
      break;
    case HSTRIKE_GROUND: {
      // ---- 地上の横線（2026-11-07 に「-.-」から変えた）----
      // 地上の推定 IAS* は対気速度ではない（台の上で止まっていても平均ピッチから 7.3 のように出る）。
      // ★ 数字は消さずに残す。地上でも本体を傾ければ動くので、推定が働いていることを確かめられる
      //   （札が真ん中を隠すが、上と下は見えるので動くのは分かる）。
      // ★ **白い線の上下に箱の色を 2px ずつ残す**（白 4px・縁 2px）。白だけだと白い数字の上で線が溶け、
      //   黒だけだと青地の上で見えにくい。縁があると数字の上でも青地の上でも線として読める。
      //   赤・橙にしないのは、この箱で赤は「較正のやり直しが必要」、橙は「GNSS 速度が止まっている」の線で、
      //   地上はどちらでもない（いつもの状態）から。
      //   地上で V/S が欠測しているときは灰色の箱にも同じ札を出す。
      const int x = mtvx + 25, lw = SCREEN_WIDTH - x - 1;
      const uint16_t box = ias_box_color(h, ias_header_value());
      header_footer.fillRect(x, 20, lw, 8, box);
      header_footer.fillRect(x, 22, lw, 4, COLOR_WHITE);
      // ★ GROUND の札は動き出したらすぐ外す（2026-11-14〜）。線は 10 秒続いてから（ias_tick()）。
      //   札が 10 秒残ると、飛んでいるのに「いつ消えるのか」と気になる。
      // ★ 外したあとは同じ白い札に線が外れるまでの残り秒数「WAIT 5s」を出す（2026-11-22〜）。
      //   線だけが残ると、あと何秒で消えるのかが分からなかった。
      const int wait = ias_ground_wait_sec();
      if (wait > 0) {
        char buf[12];
        snprintf(buf, sizeof(buf), "WAIT %ds", wait);
        header_strike_tag(mtvx + 25, SCREEN_WIDTH, buf, COLOR_WHITE, box, box);
      } else if (!ias_leaving_ground()) {
        header_strike_tag(mtvx + 25, SCREEN_WIDTH, "GROUND", COLOR_WHITE, box, box);
      }
      break;
    }
    default:
      break;
  }
}

// 画面上部 50px のヘッダーを描画して TFT の (0, 0) に転送する。
// 左: 対地速度 m/s（GNSS 速度 < 2m/s のときは灰色）。
// 右半分: 真方位 3 桁。コース警告中は赤/白反転で点滅する。
// GNSS 衛星数 = 0 のときは赤い横線で「GNSS 無効」を示す。
// 区切り縦線（mtvx）でスピードエリアと方位エリアを分けている。
//Height 50px
void draw_header() {
  TIMING_START(hdr);
  header_footer.fillScreen(COLOR_WHITE);
  header_footer.setTextWrap(false);
  header_footer.loadFont(NM_FONT_LARGE);  // Must load the font first
  int sel_col = get_gnss_mps()<NAV_MIN_GS_MPS?COLOR_GRAY:COLOR_BLACK;
  header_footer.setTextColor(sel_col, TFT_WHITE);


  header_footer.setCursor(-1, 3);
  // 100m/s以上（3桁）は小数点を省略して整数表示（右側のMT表示との重なり防止）
  float _mps = get_gnss_mps();
  header_footer.printf(_mps >= 100.0f ? "%4.0f" : "%4.1f", _mps);


  const int mtvx = SCREEN_WIDTH - 111;
  header_footer.drawFastVLine(mtvx, 0, HEADERFOOTER_HEIGHT, COLOR_GRAY);

  // 速度の単位を縦書き("m","p","s")で中央縦線のすぐ左に置く。
  // 横書き "m/s" を地図面に置いていたが、姿勢表示の場所を確保するため
  // ヘッダーの余白へ移した。右下寄せ（縦線より左）。
  {
    header_footer.loadFont(AA_FONT_SMALL);
    header_footer.setTextColor(COLOR_GRAY, COLOR_WHITE);
    const int uh = header_footer.fontHeight()-2;  // 文字の高さ（縦書きの行間に使う）
    static const char* const kUnit[3] = {"m", "p", "s"};
    for (int i = 0; i < 3; i++) {
      const int w = header_footer.textWidth(kUnit[i]);
      header_footer.setCursor(mtvx - 2 - w - i*2, HEADERFOOTER_HEIGHT - 1 - uh * (3 - i));
      header_footer.print(kUnit[i]);
    }
    header_footer.loadFont(NM_FONT_LARGE);   // 方位の3桁表示へ戻す
  }
  const IasHdr hdr = ias_header();
  if (ias_hdr_is_ias(hdr)) {
    // ---- 推定 IAS*（青い箱。地上は数字に横線と「GROUND」の札）----
    // 平均迎角は地図の上端に小さく出す（draw_gs_track）。
    draw_header_ias(mtvx, hdr, ias_header_value());
    header_strike(mtvx, hdr);
  } else if (hdr == HDR_ALPHA || hdr == HDR_PAVG) {
    const float pv = header_pitch_value(hdr);
    const uint16_t pcol = attitude_implausible(pv) ? COLOR_GRAY
                        : (hdr == HDR_PAVG && ground_warn_shown(true) ? COLOR_RED : COLOR_BLACK);
    header_footer.setTextColor(pcol, TFT_WHITE);
    draw_header_pitch(mtvx, pv, pcol);
    header_strike(mtvx, hdr);
  } else {
    // ---- 真方位 ----
    header_footer.setCursor(mtvx, 3);
    if(trackwarning_until > millis()){
      if(blink_1s()){
        header_footer.setTextColor(COLOR_RED, TFT_WHITE);
      }else{
        header_footer.fillRect(mtvx,0,111,3,COLOR_RED);
        header_footer.setTextColor(COLOR_WHITE, TFT_RED,true);
      }
      header_footer.printf("%03d", truetrack_display_deg());
      header_footer.setTextColor(sel_col, TFT_WHITE);
    }else{
      header_footer.setTextColor(sel_col, TFT_WHITE);
      header_footer.printf("%03d", truetrack_display_deg());
    }
  }

  header_footer.drawFastHLine(0,49,240,COLOR_BLACK);

  if(gnss_speed_track_invalid()){
    // この赤線は「GNSS が無いので値が無効」を示すもの。対地速度と真方位は無効になるが、
    // 平均ピッチは GNSS が無くても（ESKF が生きていれば）意味を持つので線を引かない。
    // ★ ピッチを出しているときは真方位が地図の中央上部へ移る。そちらの赤線は
    //   draw_gs_track() 側にある。判定は gnss_speed_track_invalid() の 1 か所（両方が同じものを見る）。
    const int len = header_shows_pitch() ? (mtvx - 5 - 2) : (SCREEN_WIDTH - 10);
    for(int i = 0; i < 4; i++)
      header_footer.drawFastHLine(5, 22+i, len, COLOR_RED);
    // 理由の札（2026-11-11。大きい枠の札と同じ header_strike_tag()）。置くのは対地速度の数字の上だけ。
    //   真方位をヘッダーに出しているときは線が右端まで伸びるが、1 本の線なので札は 1 枚で足りる。
    //   言葉は大きい枠の橙と同じ「NO GNSS」（理由は同じで、色が重さを表す。赤＝値が無効・橙＝精度が落ちている）。
    //   GNSS の断線・fix していない・衛星 0 をまとめて言う（fix 待ちで衛星が 3 個見えていても、使えないことに変わりはない）。
    header_strike_tag(5, mtvx - 7, "NO GNSS", COLOR_RED, COLOR_WHITE, COLOR_RED);
  }

  // ★ 受信モードの明示（docs/pons_link.md §5 / 7.2）。
  //   ミラー中は画面が機体の表示そのものになるので、
  //   「今どちらの機械を触っているのか」が分からなくなる。
  //   **枠の色**で示す: ティール = MIRROR / 赤 = NO SIGNAL（link_frame_color）。
  //   地図側のアイコンと二重化してあるので、これで足りる。
  // ★ 0.978 で左上の "RX" バッジを削除した。塗り矩形 (3,3,44,11) が
  //   m/s の桁（setCursor(-1,3) から NM_FONT_LARGE で描く）の真上に乗り、
  //   **対地速度が読めなくなっていた**。受信モードかどうかは枠の色で分かる。
  // ★ 枠の色は**生の受信状況**（MIRROR / NO SIGNAL）なので、リプレイ中・デモ中は
  //   出さない。再生の画面にティールの枠が出ると「いま機体が映っている」と読める。
  if (link_get_mode() == LINK_MODE_RX && link_live_ui_ok() && link_frame_visible()) {
    const uint16_t col = link_frame_color();
    header_footer.drawRect(0, 0, SCREEN_WIDTH, HEADERFOOTER_HEIGHT, col);
    header_footer.drawRect(1, 1, SCREEN_WIDTH - 2, HEADERFOOTER_HEIGHT - 2, col);
  }

  header_footer.pushSprite(0,0);
  TIMING_END(ts_draw_header, hdr);
}

extern float course_warning_index;


// backscreen の最下部に地図サポート情報を描画する（地図モード専用フッター）。
// 最下行に JST 時刻と Max G/S を横に並べるだけ。sAcc は左上（GS の下）へ移した。
// 緯度・経度は v0.94 で削除した（飛行中に読む場面が無く、姿勢表示の場所を圧迫していたため）。
void draw_map_footer(){
  //JST Time
  GnssTime time = get_gnss_time();
  backscreen.unloadFont();
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_BLACK);

  if (time.isValid()) {
    // ★ 最後の NAV-PVT からの経過を足して進める（GNSS が黙った・NAV-PVT が止まったとき、最後の時刻で止まらないように）。
    //   リプレイ中・デモ中は足さない（再生の一時停止や倍速では、本体の時計の経過が画面の時刻と関係ない）。
    uint32_t sec = (uint32_t)time.hour() * 3600UL + time.minute() * 60UL + time.second();
    if (!getReplayMode() && !is_demo_active())
      sec += (uint32_t)((time.centisecond() * 10UL + (millis() - get_gnss_fix_millis())) / 1000UL);
    sec = (sec + 9UL * 3600UL) % 86400UL;   // JST
    backscreen.setCursor(1, BACKSCREEN_SIZE-9);
    backscreen.printf("%02lu:%02lu:%02luJST", (unsigned long)(sec / 3600UL), (unsigned long)(sec / 60UL % 60UL),
                      (unsigned long)(sec % 60UL));
  }

  // RX モードで無信号のときは、自機（ボート）の最高速を飛行機の値と誤認しないよう隠す。
  // 機体の GNSS が止まって自機の値を出しているとき（link_sender_gnss_down）も同じ（ミラーしていなければ隠す）。
  // ★ リプレイ・デモ中は無線 OFF 扱い（link_live_ui_ok()）なので隠さない。そのとき get_maxgs() は
  //   再生・デモの速度（maxgs_own）で、受信機の設定のままでも見たい値そのもの。
  const bool hide_maxgs = link_get_mode() == LINK_MODE_RX && link_live_ui_ok() && !link_mirror_active();
  if (!hide_maxgs) {
    // 5分保持と全時間が同値の場合は片側のみ表示。異なる場合は両方表示。
    backscreen.setCursor(75, BACKSCREEN_SIZE-9);
    if (get_maxgs_5min() == get_maxgs()) {
      backscreen.printf("MaxGS %.1f(%02d:%02d)",
        get_maxgs(), get_maxgs_hour(), get_maxgs_min());
    } else {
      backscreen.printf("MaxGS%.1f(%02d:%02d)%.1f(%02d:%02d)",
        get_maxgs_5min(), get_maxgs_5min_hour(), get_maxgs_5min_min(),
        get_maxgs(),      get_maxgs_hour(),      get_maxgs_min());
    }
  }
  backscreen.loadFont(AA_FONT_SMALL);
}

// 受信モードの電池残量を 1 つ描く（組み込みフォント 6x8・サイズ 1 のまま呼ぶこと）。
// ★ **低下したら点滅させる**（自機の電池表示と同じ流儀）。赤文字と赤地の白抜きを
//   1 秒ごとに入れ替える。受信モードでは残量が s/r の 2 つ並ぶので、
//   **低いほうだけを点滅させる**（どちらを交換するのか分からないと対処できない）。
// 返り値は次に描き始める x（s の桁数が残量で変わるため、固定値では並べられない）。
static int draw_batt_part(int x, const char* s, uint16_t col, bool low) {
  const int w = 6 * (int)strlen(s);          // 組み込みフォントは 1 文字 6px
  if (low && blink_1s()) {
    header_footer.fillRect(x, 2, w, 11, COLOR_RED);
    header_footer.setTextColor(COLOR_WHITE, COLOR_RED);
  } else {
    header_footer.setTextColor(col);
  }
  header_footer.setCursor(x, 4);
  header_footer.print(s);
  return x + w;
}

// 画面下部 30px のフッターを描画して TFT の (0, 290) に転送する（HEIGHT: 30px）。
// 左: TC（真方位コース）と目的地までの距離 km。その下にナビモード名と目的地名。
// 右: バッテリー電圧（USB 接続時は "USB"。低電圧時は赤点滅 + 音声警告 60 秒ごと）。
// 右中: GNSS 衛星数（5 未満=赤背景、10 未満=オレンジ、それ以上=緑）。
// 右端: SD カード状態（緑=正常、赤=エラー）。
//HEIGHT: 30px. The footer.
void draw_footer(){
  // ★ 先に 2 引数で色を決め直して「背景を塗る」の指定を消す。header_footer はヘッダーと共用で、
  //   この下は 1 引数の setTextColor(色) で描いている。1 引数は TFT_eSPI の「背景を塗る」を戻さないので、
  //   ヘッダーで true にしたまま来ると、文字が全部その色のベタ塗りの箱になる（2026-11-07 に推定 IAS* で起きた）。
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
  header_footer.fillScreen(COLOR_WHITE);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.drawFastHLine(0,0,240,COLOR_BLACK);

  // ====Navigation.==== 選んでいる目的地までの距離と方位（プラットホームとは限らない）。
  if(currentdestination != -1 && currentdestination < destinations_count){
    // 測位前は TC も距離も出さない。未測位のときの内部位置は (0,0) なので、
    // truec は「ギニア湾から目的地を見た方位」になる。3 桁の数字として
    // それらしく読めてしまうため、距離と同じく伏せ字にする。
    bool nav_valid = get_gnss_fix() || is_demo_active();

    header_footer.setCursor(1, 1);
    header_footer.setTextColor(COLOR_MAGENTA);
    if(!nav_valid)
      header_footer.print("TC---");
    else
      header_footer.printf("TC%3d", (int)lroundf(truec) % 360);


    header_footer.setCursor(60, 1);
    header_footer.setTextColor(COLOR_BLACK);
    if(!nav_valid)
      header_footer.print("---km");
    else
      header_footer.printf(dest_dist>1000?"%.0fkm":dest_dist>100?"%.1fkm":"%.2fkm", dest_dist);
    

    if(currentdestination != -1 && currentdestination < destinations_count){
      header_footer.setCursor(1, 17);
      // 目的地へ「向かう(INTO)」か「離れる(AWAY)」かを色で区別する。
      //   INTO = 青 / AWAY = 暗いオレンジ
      // AWAY はナビ方位を 180 度反転させるモードなので、取り違えると矢印が真逆を
      // 指す。文字だけだと INTO / AWAY が似ていて飛行中に見分けにくいため色を分ける。
      // AUTO10K と通常モードで同じ配色にして、「青なら目的地の方へ」と
      // モードによらず同じ読み方ができるようにしてある。
      // ※ 白背景なので明るいオレンジ(COLOR_ORANGE)は使わない（ほぼ見えないため）。
      if(destination_mode == DMODE_FLYAWAY){
        header_footer.setTextColor(COLOR_DARKORANGE);
        header_footer.print("FLY AWAY");
      }
      if(destination_mode == DMODE_FLYINTO){
        header_footer.setTextColor(COLOR_BLUE);
        header_footer.print("FLY INTO");
      }
      if(destination_mode == DMODE_AUTO10K){
        if(auto10k_status == AUTO10K_INTO){
          header_footer.setTextColor(COLOR_BLUE);
          header_footer.print("10K INTO");
        }
        if(auto10k_status == AUTO10K_AWAY){
          header_footer.setTextColor(COLOR_DARKORANGE);
          header_footer.print("10K AWAY");
        }
      }

      header_footer.setTextColor(COLOR_MAGENTA);  // 目的地名は元の色に戻す
      header_footer.setCursor(80, 17);
      header_footer.setTextWrap(false);
      header_footer.print(extradestinations[currentdestination].name);
    }
  }

  // ====Battery====

  header_footer.setCursor(SCREEN_WIDTH - 37, 1);
  header_footer.setTextColor(COLOR_GREEN);
  // ★ 受信モードでは送信側(s)と受信側(r)の両方を "s55r42" の形で出す（docs/pons_link.md §5）。
  //   送信側が先。機体の電池が先に切れるほうが困るので、目に入る順を優先した。
  //   未受信のときは s を "--" にする（古い値を出し続けない）。
  // ★ リプレイ中・デモ中は 2 本立てにしない。s は**生のリンク**から取るので、
  //   画面の他の数字（過去のログ／仮想機体）と出どころが混ざる。
  //   下の通常表示へ落ちれば、リプレイの電圧列はそちらが正しく出す。
  // ★ 電源経路の異常が最優先。ミラー中・リプレイ中でも出す（自機が発熱している話で、
  //   画面に出している数字の話ではないため。docs/pons_power.md）。
  if (power_fault_active()) {
    header_footer.setCursor(SCREEN_WIDTH - 45, 1);
    if (blink_1s()) {
      header_footer.fillRect(SCREEN_WIDTH - 47, 0, 47, 15, COLOR_RED);
      header_footer.setTextColor(COLOR_WHITE, COLOR_RED);
    } else {
      header_footer.setTextColor(COLOR_RED);
    }
    header_footer.print("PWR!");
  }
  else if (link_get_mode() == LINK_MODE_RX && link_live_ui_ok()) {
    const float rv = get_input_voltage();    // 自機（受信機）は必ず実測値
    // ★ AA_FONT_SMALL（約12px/文字）だと最長の "s100r100" が 96px になり右端をはみ出す。
    //   組み込みフォント（6x8）に落として 48px に収める。色分けは変わらず効く。
    header_footer.unloadFont();
    header_footer.setTextSize(1);
    // ★ s は送信機のヘッダーの電池の欄そのもの（無線の「電池の表示」。lora_link/link_proto.h の LINK_BATT_*）。
    //   % は送信機が決めたものをそのまま出し、計算し直さない。2026-11-23 までは電圧が届いて受信機が % にしていて、
    //   送信機が USB で充電中（CHG 87%）に s98 と出ていた。色は下の r と同じ分け方。
    //   SW OFF のまま USB で動いている側は電池が読めないので "5V"（USB 給電）。まだ分からないときは "--"。
    char sbuf[6], rbuf[6];
    uint16_t scol;
    bool slow = false;
    int spct = 0;
    switch (link_get_sender_battery(spct)) {
    case LINK_BATT_K_SW_OFF:
      strlcpy(sbuf, "s5V", sizeof(sbuf));  scol = COLOR_DARKORANGE;
      break;
    case LINK_BATT_K_CHARGING:
      snprintf(sbuf, sizeof(sbuf), "s%d", spct);
      scol = (spct >= 100) ? COLOR_GREEN : COLOR_BLUE;
      break;
    case LINK_BATT_K_BATTERY:
      snprintf(sbuf, sizeof(sbuf), "s%d", spct);
      scol = battery_color_pct(spct);  slow = battery_low_pct(spct);
      break;
    default:
      strlcpy(sbuf, "s--", sizeof(sbuf));  scol = COLOR_GRAY;
      break;
    }
    uint16_t rcol;
    bool rlow = false;
    // 自機（power.h）。USB の挿し直し待ちも電池は充電されていないので "5V"（送信機の s と同じ）
    if (power_sw_off_on_usb() || power_charge_replug_needed()) {
      strlcpy(rbuf, "r5V", sizeof(rbuf));  rcol = COLOR_DARKORANGE;
    } else if (usb_power_present()) {
      const int rpct = power_charging_percent();
      snprintf(rbuf, sizeof(rbuf), "r%d", rpct);
      rcol = (rpct >= 100) ? COLOR_GREEN : COLOR_BLUE;
    } else {
      snprintf(rbuf, sizeof(rbuf), "r%d", battery_percent(rv));
      rcol = battery_color(rv);  rlow = (rv <= BAT_LOW_VOLTAGE);
    }
    // 右端（SCREEN_WIDTH - 4）にそろえる。桁数で幅が変わるので、先に全体の幅を測る。
    int bx = SCREEN_WIDTH - 4 - 6 * (int)(strlen(sbuf) + strlen(rbuf));
    bx = draw_batt_part(bx, sbuf, scol, slow);
    draw_batt_part(bx, rbuf, rcol, rlow);
    header_footer.loadFont(AA_FONT_SMALL);   // 後続の描画のために戻す
  }
  // リプレイ中は USB 接続でも電池表示にする。飛行時は USB が刺さっていないため、
  // 当時の画面を再現する。
  // ★ v7.1 で SW OFF のまま USB で動いているときは "SW OFF"（暗い橙。満充電にならない合図）。
  //   電池電圧は読めないので、下の残量表示へ落とすと 0% になる。
  // ★ SW ON での USB 充電中は、回路物理モデルから逆算した充電残量 %（"CHG 72%" / 満充電時は "FULL"）
  //   を表示し、充電中であることを明示する（docs/pons_charge_estimation.md）。
  else if ((usb_power_present() || power_sw_off_on_usb()) && !replay_voltage_active()) {
    char chgbuf[12];
    uint16_t chgcol;
    if (power_sw_off_on_usb()) {
      strlcpy(chgbuf, "SW OFF", sizeof(chgbuf));
      chgcol = COLOR_DARKORANGE;
    } else if (power_charge_replug_needed()) {
      // USB のまま SW が入った。USB を挿し直すまで充電されないことがある（power.cpp の sw_off_tick()。2026-11-25〜）
      strlcpy(chgbuf, "REPLUG", sizeof(chgbuf));
      chgcol = COLOR_DARKORANGE;
    } else {
      const int chg_pct = power_charging_percent();
      if (chg_pct >= 100) {
        strlcpy(chgbuf, "FULL", sizeof(chgbuf));
        chgcol = COLOR_GREEN;
      } else {
        snprintf(chgbuf, sizeof(chgbuf), "CHG %d%%", chg_pct);
        chgcol = COLOR_BLUE;
      }
    }
    // ★ この欄に使えるのは右端から 48px まで。左隣の衛星数（"12sats"）が x=140〜188 を使い、
    //   しかも後から描かれる。AA_FONT_SMALL だと "CHG 64%" は 64px、"SW OFF" は 51px あり、
    //   はみ出した頭（"C"）が衛星数の文字や赤箱に潰れて読めなかった。
    //   収まらないときは受信モードの s/r 表示と同じく組み込みフォント（1 文字 6px）へ落とす。
    const int CHG_FIELD_W = 48;
    int w = header_footer.textWidth(chgbuf);
    const bool small = (w > CHG_FIELD_W);
    if (small) {
      header_footer.unloadFont();
      header_footer.setTextSize(1);
      w = 6 * (int)strlen(chgbuf);
    }
    header_footer.setCursor(SCREEN_WIDTH - 2 - w, small ? 4 : 1);   // 縦位置は draw_batt_part() と同じ
    header_footer.setTextColor(chgcol);
    header_footer.print(chgbuf);
    if (small) header_footer.loadFont(AA_FONT_SMALL);   // 後続の描画（衛星数・SD）のために戻す
  } else {
    header_footer.setCursor(SCREEN_WIDTH - 45, 1);
    float input_voltage = get_display_voltage();
    int bat_pct = battery_percent(input_voltage);
    if (input_voltage <= BAT_LOW_VOLTAGE) {
      if(!blink_1s()){
        header_footer.setTextColor(COLOR_RED);
      }else{
        header_footer.fillRect(SCREEN_WIDTH-47,0, 47,15, COLOR_RED);
        header_footer.setTextColor(COLOR_WHITE,COLOR_RED);
      }
      header_footer.printf("%d%%", bat_pct);
      // ★ 警告音とログはここには置かない。**描画関数の中に警報を書くと、
      //   その画面を出しているときしか鳴らない。** 実際この関数は地図画面からしか
      //   呼ばれず、しかも受信モードでは上の分岐に入るため、
      //   「設定画面を開いている間」と「受信モード（＝ボートとプラットフォームの常態）」で
      //   一度も鳴らなかった。発報は loop() の最上位（他の警報と同じ場所）に移した。
    } else {
      // 警告域より上は点滅させないので、色は battery_color() にそのまま任せられる
      //（マゼンタ=50%未満 / 緑=それ以上）。警告域だけは上の分岐で点滅させている。
      header_footer.setTextColor(battery_color(input_voltage));
      header_footer.printf("%d%%", bat_pct);
    }
  }
  // ====GNSS====
  // 0 個は赤地に白字と白地に赤字を交互に（FOOTER_SATS0_BLINK_MS）。1〜4 個は赤地に白字、14 個までは橙、15 個から緑。
  // 分からないとき（リプレイで列が無い・ミラー中に回転枠 3 をまだ受けていない）は灰色の衛星アイコン＋「--」。
  {
    const int ns = get_gnss_numsat();
    const int sx = SCREEN_WIDTH - 101, sw = 44, sh = 15;
    const bool red_box = (ns == 0) ? ((millis() / FOOTER_SATS0_BLINK_MS) % 2 == 0)
                                   : (ns < 5);
    uint16_t fg_col;
    if (ns == GNSS_NUMSAT_UNKNOWN) {
      fg_col = COLOR_GRAY;
      header_footer.setTextColor(fg_col);
    } else if (red_box) {
      fg_col = COLOR_WHITE;
      header_footer.fillRect(sx, 1, sw, sh, COLOR_RED);
      header_footer.setTextColor(fg_col, COLOR_RED);
    } else if (ns == 0) {
      fg_col = COLOR_RED;
      header_footer.setTextColor(fg_col, COLOR_WHITE);   // 0 個の白地の相
    } else if (ns < 15) {
      fg_col = COLOR_DARKORANGE;
      header_footer.setTextColor(fg_col);
    } else {
      fg_col = COLOR_GREEN;
      header_footer.setTextColor(fg_col);
    }
    char satbuf[8];
    if (ns == GNSS_NUMSAT_UNKNOWN) strlcpy(satbuf, "--", sizeof(satbuf));
    else                           snprintf(satbuf, sizeof(satbuf), "%d", ns);
    const int tw = header_footer.textWidth(satbuf);
    const int ix = sx + (sw - (ICON_SAT_W + 2 + tw)) / 2;
    draw_mask(header_footer, ix, 2, ICON_SAT_W, ICON_SAT_H, ICON_SAT, fg_col);
    header_footer.setCursor(ix + ICON_SAT_W + 2, 1);
    header_footer.print(satbuf);
  }

  

  // ====SD==== draw
  if (good_sd()) {
    header_footer.fillRect(SCREEN_WIDTH - 22, 15, 22, 15, COLOR_GREEN);
    header_footer.setTextColor(COLOR_WHITE, COLOR_GREEN);
  } else {
    header_footer.fillRect(SCREEN_WIDTH - 22, 15, 22, 15, COLOR_RED);
    header_footer.setTextColor(COLOR_WHITE, COLOR_RED);
  }
  header_footer.setCursor(SCREEN_WIDTH - 20,16);
  header_footer.print("SD");

  header_footer.pushSprite(0,290);
}


// mapdata 構造体が持つポリゴン座標列を backscreen に折れ線（drawLine）で描画する。
// 各座標を latLonToXY() でスクリーン座標に変換し、両端いずれかが画面内の辺のみ描画する（画面外スキップ最適化）。
void draw_map(float mapUpDirection, double center_lat, double center_lon, float mapScale, const mapdata* mp, uint16_t color) {
  if (mp->size < 2) return;

  // 隣り合う 2 点しか使わないので、直前の点だけ持って回す。
  // 以前は全点を可変長配列（cord_tft points[mapsize]）へ展開していたが、
  // SD の mapdata.csv は点数に上限が無いため、大きなポリゴンを入れると
  // スタックを圧迫した（8 Byte/点。5000 点なら 40KB）。
  cord_tft prev = latLonToXY(mp->cords[0][1], mp->cords[0][0],
                             center_lat, center_lon, mapScale, mapUpDirection);
  for (int i = 1; i < mp->size; i++) {
    cord_tft cur = latLonToXY(mp->cords[i][1], mp->cords[i][0],
                              center_lat, center_lon, mapScale, mapUpDirection);
    // 画面外の判定は draw_clipped_line に任せる。
    // 以前は「両端とも画面外なら描かない」としていたが、画面を横切る長い線分は
    // 両端とも画面外になるため、高倍率で辺が消えていた。
    draw_clipped_line(prev.x, prev.y, cur.x, cur.y, color);
    prev = cur;
  }
}


// ============================================================
// スキャンライン多角形塗りつぶし（even-odd / 偶奇規則）
// ------------------------------------------------------------
// TFT_eSPI には fillTriangle / fillRect / fillCircle しかなく、琵琶湖のような
// 凹凸のある形や「島＝穴」を塗れないため自前で実装する。
//
// 原理: 画面を 1 行ずつ横に走査し、その行を横切る辺との交点を全部求めて
//       x でソートし、2 つずつペアにした区間を drawFastHLine で塗る。
//
//    y=100 の行 ──────────────────────────────
//               ╱‾‾‾‾‾‾‾‾‾╲
//              ╱    ╱▲╲    ╲        ▲ = 竹島（湖の中の島）
//    ─────────┤    ╱   ╲    ├────────
//             x1  x2    x3   x4      → [x1,x2] と [x3,x4] を塗る
//
// even-odd を使う理由:
//   「半直線との交差回数が奇数なら内側」という規則なので、リングの回転方向
//   （時計回り/反時計回り）を一切気にしなくてよい。もう一方の流儀である
//   nonzero winding rule だと島リングを逆向きに格納する前処理が必要になるが、
//   OSM データも既存の map_biwako も向きが保証されていない。
//   湖リングと島リングをまとめて 1 回で渡すだけで、島が自動的に穴として抜ける。
// ============================================================

// ============================================================
// 線分の画面クリップ（Cohen–Sutherland）
// ------------------------------------------------------------
// TFT_eSPI の drawWedgeLine は境界ボックスを clipWindow() で切るものの、
// 走査開始行 ys に「クリップ前の端点 y」をそのまま使っている:
//
//     if (!clipWindow(&x0, &y0, &x1, &y1)) return;
//     int32_t ys = ay;                      // ← クリップ前の端点
//     for (int32_t yp = ys; yp <= y1; yp++) // ← 画面外の分だけ空回りする
//
// このため端点が画面から数千 px 外にあると、外側ループがその回数だけ回り、
// 1 フレームに数百 ms かかる（最大拡大で実測 380ms）。drawLine の Bresenham も
// 同様に画面外を 1px ずつ歩く。
// 描画前にここで画面矩形へ切っておけば、どの縮尺でも端点は必ず画面付近に収まる。
// ============================================================
#define CLIP_MARGIN 4  // 太線の端キャップが画面端で欠けないよう少し外側で切る

// 座標は最大倍率で ±数万 px になるため、交点計算は double で行う。
// float だと桁落ちでクリップ後の線が元の線から最大 6px ずれる（実測）。
static inline int clip_outcode(double x, double y) {
  const double lo = -CLIP_MARGIN, hi = BACKSCREEN_SIZE - 1 + CLIP_MARGIN;
  int c = 0;
  if (x < lo) c |= 1; else if (x > hi) c |= 2;
  if (y < lo) c |= 4; else if (y > hi) c |= 8;
  return c;
}

// 線分を画面矩形にクリップする。完全に画面外なら false（描画不要）。
bool clip_line_to_screen(int* px0, int* py0, int* px1, int* py1) {
  const double lo = -CLIP_MARGIN, hi = BACKSCREEN_SIZE - 1 + CLIP_MARGIN;
  double x0 = *px0, y0 = *py0, x1 = *px1, y1 = *py1;
  int c0 = clip_outcode(x0, y0);
  int c1 = clip_outcode(x1, y1);

  for (int guard = 0; guard < 8; guard++) {
    if (!(c0 | c1)) break;        // 両端とも画面内
    if (c0 & c1) return false;    // 同じ側に両端がある = 交差しない
    const int c = c0 ? c0 : c1;
    double x = 0, y = 0;
    if (c & 8) { x = x0 + (x1 - x0) * (hi - y0) / (y1 - y0); y = hi; }
    else if (c & 4) { x = x0 + (x1 - x0) * (lo - y0) / (y1 - y0); y = lo; }
    else if (c & 2) { y = y0 + (y1 - y0) * (hi - x0) / (x1 - x0); x = hi; }
    else { y = y0 + (y1 - y0) * (lo - x0) / (x1 - x0); x = lo; }
    if (c == c0) { x0 = x; y0 = y; c0 = clip_outcode(x0, y0); }
    else { x1 = x; y1 = y; c1 = clip_outcode(x1, y1); }
  }
  // 切り捨てではなく四捨五入。切り捨てだと負側で外へ、正側で内へ寄り、
  // クリップ前の線から余計にずれる。
  *px0 = (int)lround(x0); *py0 = (int)lround(y0);
  *px1 = (int)lround(x1); *py1 = (int)lround(y1);
  return true;
}


#define VM_MAX_EDGES 2048  // 同時に扱える辺の数（12 Byte/辺 = 24KB）

// スキャンライン用の辺。ET/AET のどちらか一方にしか属さないので next を共用できる。
struct scan_edge {
  float x;        // 現在のスキャンラインにおける交点 x
  float dxdy;     // 1 行進むごとの x の増分（= 1/傾き）
  int16_t y_bot;  // この y に達したら除外する（半開区間 [y_top, y_bot)）
  int16_t next;   // 連結リストの次の辺 index（-1 = 終端）
};

static scan_edge s_edges[VM_MAX_EDGES];
static int16_t s_et[BACKSCREEN_SIZE];  // Edge Table: 各行から開始する辺のリスト先頭
static int16_t s_aet_buf[VM_MAX_EDGES / 4];  // Active Edge Table のソート用一時配列

// 複数リングをまとめて even-odd で塗りつぶす。
//   xs/ys      : 全リングの点を連結したスクリーン座標の配列
//   ring_start : リング i の点は [ring_start[i], ring_start[i+1]) の範囲。要素数は nrings+1
//   nrings     : リング数（湖本体 + 島、など）
// 各リングは暗黙に閉じている（最後の点から最初の点へ辺を張る）。
// 辺数が VM_MAX_EDGES を超える場合は中途半端な塗りを避けるため何も描かず false を返す。
bool fill_polygon_evenodd(const int16_t* xs, const int16_t* ys,
                          const uint16_t* ring_start, uint8_t nrings, uint16_t color) {
  const int H = BACKSCREEN_SIZE;
  const int W = BACKSCREEN_SIZE;

  if (nrings == 0) return true;
  if (ring_start[nrings] > VM_MAX_EDGES) return false;  // 辺の総数は点の総数と等しい

  for (int i = 0; i < H; i++) s_et[i] = -1;

  int nedges = 0;
  int y_min = H, y_max = 0;

  // ---- Edge Table の構築 ----
  for (uint8_t r = 0; r < nrings; r++) {
    const uint16_t beg = ring_start[r];
    const uint16_t end = ring_start[r + 1];
    const int n = end - beg;
    if (n < 3) continue;  // 3 点未満は面にならない

    for (int i = 0; i < n; i++) {
      const int j = (i + 1 == n) ? 0 : (i + 1);  // 最後の点は最初の点へ閉じる
      int x0 = xs[beg + i], y0 = ys[beg + i];
      int x1 = xs[beg + j], y1 = ys[beg + j];

      if (y0 == y1) continue;  // 水平な辺は交点を作らないので無視
      if (y0 > y1) {           // 常に上から下へ向くように揃える
        int t = x0; x0 = x1; x1 = t;
        t = y0; y0 = y1; y1 = t;
      }
      if (y1 <= 0 || y0 >= H) continue;  // 画面の上下に完全に外れている

      const float dxdy = (float)(x1 - x0) / (float)(y1 - y0);
      float x_top = (float)x0;
      int y_top = y0;
      if (y_top < 0) {  // 画面上端でクリップし、その行での x を求め直す
        x_top += dxdy * (float)(0 - y_top);
        y_top = 0;
      }
      const int y_bot = (y1 > H) ? H : y1;  // 半開区間なので下端は含まない
      if (y_top >= y_bot) continue;

      if (nedges >= VM_MAX_EDGES) return false;
      s_edges[nedges].x = x_top;
      s_edges[nedges].dxdy = dxdy;
      s_edges[nedges].y_bot = (int16_t)y_bot;
      s_edges[nedges].next = s_et[y_top];
      s_et[y_top] = (int16_t)nedges;
      nedges++;

      if (y_top < y_min) y_min = y_top;
      if (y_bot > y_max) y_max = y_bot;
    }
  }
  if (nedges == 0) return true;

  // ---- 走査 ----
  // ポリゴンが画面の一部にしか無い場合に全 240 行を回らないよう y_min..y_max に限定する。
  int aet_n = 0;
  for (int y = y_min; y < y_max; y++) {
    // ★ 大きな面（公園・湖・建物の多い区画）は 1 枚で数 ms かかるので、16 行ごとに IMU を引き取る
    //   （2026-11-11〜。src/vectormap.cpp のレコードごとの呼び出しと同じ理由）。周期内なら即戻る。
    if (((y - y_min) & 15) == 0) imu_service_if_due();
    // この行から始まる辺を AET に追加
    for (int e = s_et[y]; e != -1; e = s_edges[e].next) {
      if (aet_n < (int)(sizeof(s_aet_buf) / sizeof(s_aet_buf[0]))) s_aet_buf[aet_n++] = (int16_t)e;
    }
    // 下端に達した辺を除外（半開区間なので y_bot == y で抜ける）
    int w = 0;
    for (int i = 0; i < aet_n; i++) {
      if (s_edges[s_aet_buf[i]].y_bot > y) s_aet_buf[w++] = s_aet_buf[i];
    }
    aet_n = w;

    // x で挿入ソート（アクティブな辺は通常ごく少数なので十分速い）
    for (int i = 1; i < aet_n; i++) {
      const int16_t key = s_aet_buf[i];
      const float kx = s_edges[key].x;
      int j = i - 1;
      while (j >= 0 && s_edges[s_aet_buf[j]].x > kx) {
        s_aet_buf[j + 1] = s_aet_buf[j];
        j--;
      }
      s_aet_buf[j + 1] = key;
    }

    // 交点を 2 つずつペアにして塗る（奇数番目の区間＝内側）
    for (int i = 0; i + 1 < aet_n; i += 2) {
      // ピクセル中心規則: 隣接ポリゴンで同じ画素を二重に塗らないよう ceil / ceil-1 で取る
      int xa = (int)ceilf(s_edges[s_aet_buf[i]].x);
      int xb = (int)ceilf(s_edges[s_aet_buf[i + 1]].x) - 1;
      if (xb < 0 || xa >= W || xa > xb) continue;
      if (xa < 0) xa = 0;
      if (xb >= W) xb = W - 1;
      backscreen.drawFastHLine(xa, y, xb - xa + 1, color);
    }

    // 次の行に向けて交点を進める
    for (int i = 0; i < aet_n; i++) s_edges[s_aet_buf[i]].x += s_edges[s_aet_buf[i]].dxdy;
  }
  return true;
}




// 琵琶湖 HPA 競技コースの緑の基準線を描画する:
//   - PLA（スタート）から N パイロン・W パイロン・竹島 への緑の基準線
//   - PLA を中心とした 10.975km 円（公式ルール: 第 1 レグ往路距離）
//   - PLA を中心とした 1.0km 円（公式ルール: 折り返し後の距離）
// 描画順の都合でパイロンのアイコン（draw_pilon_takeshima_marks）とは分けてある。
// 線はマゼンタの誘導ラインより先に描いて下のレイヤーに、アイコンは後に描いて上のレイヤーにする。
#define PILON_LINE_WIDTH 3          // PLA→パイロン基準線の太さ [px]
#define CENTERLINE_WIDTH 2          // PLA センターライン（N/W パイロンの中間方位線）の太さ [px]
#define CENTERLINE_INNER_KM 1.0     // センターラインの描き始め（1km 円上）
#define CENTERLINE_OUTER_KM 10.975  // センターラインの描き終わり（10.975km 円上）
void draw_pilon_takeshima_line(double mapcenter_lat, double mapcenter_lon, float scale, float upward) {
  cord_tft pla = latLonToXY(pla_lat, pla_lon, mapcenter_lat, mapcenter_lon, scale, upward);
  cord_tft n_pilon = latLonToXY(pilon_north_lat, pilon_north_lon, mapcenter_lat, mapcenter_lon, scale, upward);
  cord_tft s_pilon = latLonToXY(pilon_south_lat, pilon_south_lon, mapcenter_lat, mapcenter_lon, scale, upward);
  cord_tft takeshima = latLonToXY(takeshima_lat_v, takeshima_lon_v, mapcenter_lat, mapcenter_lon, scale, upward);


  // PLA → 北/南パイロンの線は飛行中に最も見る基準線なので 3px 幅で太く描く（竹島線は 1px のまま）
  draw_clipped_wideline(pla.x, pla.y, n_pilon.x, n_pilon.y, PILON_LINE_WIDTH, COLOR_BLUE);
  draw_clipped_line(pla.x, pla.y, takeshima.x, takeshima.y, COLOR_GREEN);
  draw_clipped_wideline(pla.x, pla.y, s_pilon.x, s_pilon.y, PILON_LINE_WIDTH, COLOR_BLUE);

  // 2本のパイロン基準線の「角度的な中間」を通るセンターライン（オレンジ）。
  // 方位はパイロン座標から実行時に計算するので、パイロンが移動しても自動で追従する。
  // 1km 円〜10.975km 円の間だけ描き、PLA 付近のスタート台・1km パイロンのアイコンを隠さない。
  double centerline_bearing = pla_centerline_bearing_rad();
  double inner_lat, inner_lon, outer_lat, outer_lon;
  calculatePointFromBearing(pla_lat, pla_lon, centerline_bearing, CENTERLINE_INNER_KM, inner_lat, inner_lon);
  calculatePointFromBearing(pla_lat, pla_lon, centerline_bearing, CENTERLINE_OUTER_KM, outer_lat, outer_lon);
  cord_tft cl_inner = latLonToXY(inner_lat, inner_lon, mapcenter_lat, mapcenter_lon, scale, upward);
  cord_tft cl_outer = latLonToXY(outer_lat, outer_lon, mapcenter_lat, mapcenter_lon, scale, upward);
  draw_clipped_wideline(cl_inner.x, cl_inner.y, cl_outer.x, cl_outer.y, CENTERLINE_WIDTH, COLOR_ORANGE);

  // 公式ルール 10.975km for first leg outbound.
  backscreen.drawCircle(pla.x, pla.y, scale*10.975f/cos(radians(35.29)),COLOR_GREEN);
  // 公式ルール 1.0km リターンフライト。
  backscreen.drawCircle(pla.x, pla.y, scale*1.0f/cos(radians(35.29)),COLOR_GREEN);
}

// 琵琶湖 HPA 競技コースのアイコンを描画する:
//   - N パイロン・W パイロン・1km 地点: オレンジ塗りつぶし三角形（パイロンマーク）
//   - PLA: 青地に黄色の小三角形 + 赤線（スタート台の簡易表示）
// マゼンタの誘導ラインより後に呼び、アイコンが隠れないようにする。
void draw_pilon_takeshima_marks(double mapcenter_lat, double mapcenter_lon, float scale, float upward) {
  cord_tft pla = latLonToXY(pla_lat, pla_lon, mapcenter_lat, mapcenter_lon, scale, upward);
  cord_tft n_pilon = latLonToXY(pilon_north_lat, pilon_north_lon, mapcenter_lat, mapcenter_lon, scale, upward);
  cord_tft s_pilon = latLonToXY(pilon_south_lat, pilon_south_lon, mapcenter_lat, mapcenter_lon, scale, upward);
  cord_tft pilon_1km = latLonToXY(pilon_1km_lat, pilon_1km_lon, mapcenter_lat, mapcenter_lon, scale, upward);

  if(!n_pilon.isOutsideTft()){
    backscreen.fillTriangle(n_pilon.x-3,n_pilon.y,n_pilon.x+3,n_pilon.y,n_pilon.x,n_pilon.y-9, COLOR_ORANGE);
    backscreen.drawTriangle(n_pilon.x-3,n_pilon.y,n_pilon.x+3,n_pilon.y,n_pilon.x,n_pilon.y-9, COLOR_BLACK);
  }
  if(!s_pilon.isOutsideTft()){
    backscreen.fillTriangle(s_pilon.x-3,s_pilon.y,s_pilon.x+3,s_pilon.y,s_pilon.x,s_pilon.y-9, COLOR_ORANGE);
    backscreen.drawTriangle(s_pilon.x-3,s_pilon.y,s_pilon.x+3,s_pilon.y,s_pilon.x,s_pilon.y-9, COLOR_BLACK);
  }
  if(!pilon_1km.isOutsideTft()){
    backscreen.fillTriangle(pilon_1km.x-3,pilon_1km.y,pilon_1km.x+3,pilon_1km.y,pilon_1km.x,pilon_1km.y-9, COLOR_ORANGE);
    backscreen.drawTriangle(pilon_1km.x-3,pilon_1km.y,pilon_1km.x+3,pilon_1km.y,pilon_1km.x,pilon_1km.y-9, COLOR_BLACK);
  }
  if(!pla.isOutsideTft()){
    backscreen.fillRect(pla.x-3, pla.y-2, 6, 8, COLOR_BLUE);
    backscreen.fillTriangle(pla.x-2, pla.y-1, pla.x+1, pla.y-1, pla.x, pla.y+3, COLOR_YELLOW);
    backscreen.drawLine(pla.x-2, pla.y-2, pla.x+2, pla.y-2, COLOR_RED);
    backscreen.drawLine(pla.x-2, pla.y-3, pla.x+2, pla.y-3, COLOR_RED);
  }

}





// GNSS 状態に応じたステータスの箱を backscreen に表示する（push_backscreen() の最後から呼ぶ）。
// 優先順位:
//   1. GNSS モジュール未接続 → 以降のフィックス表示はせず終了。
//      警告自体は draw_gnss_disconnect_warning()（push_backscreen() 内）が最上位レイヤーで描く。
//   2. GNSS 未フィックス → "Scanning GNSS..." + ドットアニメーション。
//   3. 衛星数 = 0 → "Weak GNSS Signal" + スキャン中表示（数が分からないとき＝GNSS_NUMSAT_UNKNOWN は出さない）。
// ★ 位置は自機アイコンの下（TRACKUP は尾翼の下 192、NORTHUP は 145）。そこがほかの通知の箱と重なるときは、
//   空いている段を上から探して置く（notice_free。2026-11-08 までは位置が固定で、無信号・送信前チェック・
//   SW OFF・高温・電源の異常の箱と重なって半分隠れていた）。どこも空いていなければ既定の位置に描く。
// ★ 2026-11-08 までは .ino が地図を描く途中で呼んでいた。ほかの箱より後に描かないと空きが分からないので、
//   push_backscreen() の最後へ移した。
void draw_nomapdata() {
  // ★ **供給元ごとに答える**（gnss_speed_track_invalid() と同じ考え方。BUG-69）。ミラー中は機体の GNSS の状態だけを見る
  //   （get_gnss_fix() と衛星数は機体の値に差し替わるが、接続は自機の値なので、以前は自機の GNSS が抜けていると
  //   機体が未測位でも箱が出ず、機体の GNSS が抜けた（LINK_ST_GNSS_LOST）ときも見ていなかった）。
  // 自機の GNSS が未接続（黙っている）ときの警告は別の箱
  if (!link_mirror_active() && !get_gnss_connection() && !getReplayMode() && !is_demo_active()) return;
  const bool scanning = gnss_shown_no_fix();   // ユーザー LED の点滅（loop_userled）と同じ判定（gnss.cpp）
  const bool weak     = !scanning && get_gnss_numsat() == 0 && !is_demo_active();
  if (!scanning && !weak) return;

  const int bx = 5, bw = SCREEN_WIDTH - 5 * 2, bh = 30 + 5 * 2;
  int box_y = is_trackupmode() ? (get_self_cy() + 12) : 145;
  if (!notice_free(box_y, bh)) {
    static const int16_t kAlt[] = {192, 148, 104, 82, 40};   // 下から順に、自機アイコンにかかりにくい段
    for (int16_t y : kAlt) {
      if (notice_free(y, bh)) { box_y = y; break; }
    }
  }
  const uint16_t col = scanning ? COLOR_ORANGE : COLOR_RED;
  begin_notice_box(bx, box_y, bw, bh, col);
  backscreen.setTextSize(1);
  backscreen.loadFont(AA_FONT_SMALL);   // 前に描いた箱が unloadFont() していることがあるので自分で読む
  const int dotCount = (millis() / 900) % 10;
  char text[28];
  if (scanning) {
    backscreen.setCursor(42, box_y + 5);
    backscreen.print("Scanning GNSS Signal");
    snprintf(text, sizeof(text), "Stand by for fix%.*s", dotCount, "..........");
  } else {
    backscreen.setCursor(56, box_y + 5);
    backscreen.print("Weak GNSS Signal");
    snprintf(text, sizeof(text), "Scanning signal%.*s", dotCount, "..........");
  }
  backscreen.setCursor(45, box_y + 20);
  backscreen.print(text);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);   // 地図用の色へ戻す（このファイルの約束）
}

unsigned long lastdrawn_sddetail = 0;
extern char sdfiles[20][32];
extern int sdfiles_size[20]; 
extern volatile int max_page;  // Core1 が更新する（実体は mysd.cpp・volatile）
volatile bool loading_sddetail = true;
bool sd_detail_loading_displayed = false;

// SD カードのファイル一覧画面を描画する（screen_mode == MODE_SDDETAIL 時）。
// browse_sd() の結果（sdfiles[]）を使って 20 エントリ / ページで表示する。
// loading_sddetail=true の間は "Stand by..." または "No SD card" を表示。
// ファイルサイズは KB 単位で右端に表示する。
// 描画完了後に sd_detail_loading_displayed フラグを更新する。
// 意図して直さない（2026-11-14 の監査）: backscreen のフォント・色を頭で決め直していない（前の画面のまま入る。いま問題は出ていない）
void draw_sddetail(int page) {
  lastdrawn_sddetail = millis();
  header_footer.fillScreen(COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 11);  // +10px（variodetail と同じオフセット）
  if(max_page >= 0 && !loading_sddetail)
    header_footer.printf("SD DETAIL  %d/%d",page%(max_page+1)+1,max_page+1);
  else
    header_footer.printf("SD DETAIL  loading...");

  header_footer.pushSprite(0, -10);  // 10px 上にずらして底辺を y=39 に合わせ backscreen との重複を解消
  
  backscreen.fillScreen(COLOR_WHITE);
  
  if(!loading_sddetail){
    for(int i= 0; i< 20; i++){
      backscreen.setCursor(10,i*12);
      backscreen.print(sdfiles[i]);
    }

    backscreen.unloadFont();
    backscreen.setTextSize(1);
    for(int i= 0; i< 20; i++){
      if(sdfiles_size[i] != 0){
        backscreen.setCursor(SCREEN_WIDTH-40,i*12+4);
        backscreen.printf("%dKB",(int)(sdfiles_size[i]/1024)+1);
      }
    }
    backscreen.loadFont(AA_FONT_SMALL);
    sd_detail_loading_displayed = false;
  }else{
    sd_detail_loading_displayed = true;
    backscreen.setCursor(80,100);
    if(digitalRead(SD_DETECT)){
      backscreen.print("No SD card ...");
    }else
      backscreen.print("Stand by ...");
  }
  backscreen.pushSprite(0,40);

  // フッター: setup回数（左） / SD検出状態（中央） / SDIO or SPI 状態（右）
  header_footer.fillScreen(COLOR_WHITE);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.drawFastHLine(0, 0, SCREEN_WIDTH, COLOR_BLACK);
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
  header_footer.setCursor(1, 1);
  header_footer.printf("SETUP: %d", get_sd_setup_count());
  header_footer.setCursor(SCREEN_WIDTH / 2 - 30, 1);
  if (!digitalRead(SD_DETECT)) {
    header_footer.setTextColor(COLOR_GREEN, COLOR_WHITE);
    header_footer.print("DET:OK");
  } else {
    header_footer.setTextColor(COLOR_RED, COLOR_WHITE);
    header_footer.print("DET:NO");
  }
  header_footer.setCursor(SCREEN_WIDTH - 55, 1);
  if (get_sd_use_spi()) {
    header_footer.setTextColor(COLOR_RED, COLOR_WHITE);
    header_footer.print("SPI");
  } else {
    header_footer.setTextColor(COLOR_GREEN, COLOR_WHITE);
    header_footer.print("SDIO");
  }
  header_footer.pushSprite(0, SCREEN_HEIGHT - 40);
}


// ===== リプレイ選択画面 =====
volatile bool loading_replaylist = true;   // Core1 でファイル一覧を取得中
bool replay_loading_displayed = false;     // "Stand by..." を表示中か（読み込み完了時の再描画判定用）

// REPLAY/DEMO 画面（リプレイする対象かデモの地点を選ぶ。screen_mode == MODE_REPLAYSELECT 時）を描画する。
// 1ページ 20 行（12px ピッチ）。先頭に固定項目（OFF / DEMO の地点 / リプレイの設定）、
// 続けて SD 上の飛行 CSV、最後に Return が並ぶ。項目モデルは mysd.cpp の
// replay_menu_item() が管理しており、ボタン処理側と共有している。
// cursor: 現在のカーソル位置（通し番号）。マゼンタで表示する。
void draw_replayselect(int page, int cursor) {
  int pagecount = replay_menu_page_count();
  const bool demo = is_demo_active();

  // --- ヘッダー ---
  // ★ 内蔵フォント ×2 は 12px/文字。右上の丸（x=222〜）まで 18 文字なので、
  //   "REPLAY/DEMO 10/12"（17 文字）までは入る。読み込み中はページ数を出さない。
  header_footer.fillScreen(COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 11);  // +10px（sddetail と同じオフセット）
  if (!loading_replaylist)
    header_footer.printf("REPLAY/DEMO %d/%d", page + 1, pagecount);
  else
    header_footer.print("REPLAY/DEMO");
  // 状態マーク。設定メニューの REPLAY/DEMO 行と同じ意味（緑の丸＝通常 GNSS、赤の ×＝再生中かデモ中）。
  draw_status_mark(header_footer, 228, 18, 6, (getReplayMode() || demo) ? COLOR_RED : COLOR_GREEN);
  header_footer.pushSprite(0, -10);

  // --- リスト本体 ---
  backscreen.fillScreen(COLOR_WHITE);
  // variodetail 等から戻ると unloadFont() された状態のことがあるため明示的にロードする
  backscreen.loadFont(AA_FONT_SMALL);

  if (!loading_replaylist) {
    char label[40];
    int  fsize = 0;
    for (int r = 0; r < REPLAY_LIST_ROWS; r++) {
      int index = page * REPLAY_LIST_ROWS + r;
      ReplayItemType type = replay_menu_item(index, page, label, sizeof(label), &fsize);
      if (type == RITEM_NONE) continue;

      uint16_t col = COLOR_BLACK;
      if (index == cursor) {
        col = COLOR_MAGENTA;            // カーソル位置
      } else if (type == RITEM_OFF || type == RITEM_RETURN ||
                 type == RITEM_FLIGHTONLY || type == RITEM_SPEED ||
                 type == RITEM_SOURCE) {
        col = COLOR_BLUE;               // 操作項目はファイル名と区別する
      } else if (getReplayMode() && replay_filename_is(label)) {
        col = COLOR_GREEN;              // 現在再生中のファイル
      } else if (type == RITEM_DEMO && demo &&
                 replay_menu_demo_site(index) == (int)get_demo_site()) {
        col = COLOR_GREEN;              // 現在デモ中の地点
      }

      backscreen.setTextColor(col, COLOR_WHITE);
      backscreen.setCursor(10, r * 12);
      backscreen.print(label);
    }

    // ファイルサイズは小さい内蔵フォントで右端に描く（sddetail と同じ流儀）
    backscreen.unloadFont();
    backscreen.setTextSize(1);
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    for (int r = 0; r < REPLAY_LIST_ROWS; r++) {
      int index = page * REPLAY_LIST_ROWS + r;
      if (replay_menu_item(index, page, label, sizeof(label), &fsize) == RITEM_FILE && fsize != 0) {
        backscreen.setCursor(SCREEN_WIDTH - 40, r * 12 + 4);
        backscreen.printf("%dKB", (int)(fsize / 1024) + 1);
      }
    }
    backscreen.loadFont(AA_FONT_SMALL);
    replay_loading_displayed = false;
  } else {
    replay_loading_displayed = true;
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    backscreen.setCursor(80, 100);
    if (digitalRead(SD_DETECT))
      backscreen.print("No SD card ...");
    else
      backscreen.print("Stand by ...");
  }
  backscreen.pushSprite(0, 40);

  // --- フッター: 現在の再生状態 ---
  header_footer.fillScreen(COLOR_WHITE);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.drawFastHLine(0, 0, SCREEN_WIDTH, COLOR_BLACK);
  header_footer.setCursor(1, 1);
  if (getReplayMode()) {
    header_footer.setTextColor(COLOR_RED, COLOR_WHITE);
    // この画面を開いている間は再生を一時停止しているので PAUSED と表示する
    // ★ ファイル名だけを出し、折り返さない（2026-11-14、BUG-123）。受信ログの "received/..." を付けると 240px を越えて
    //   2 行目へ折り返し、フッターが崩れていた
    const char* fn = get_replay_filename();
    const char* slash = strrchr(fn, '/');
    header_footer.setTextWrap(false);
    header_footer.printf("PAUSED x%d: %s", get_replay_speed(), slash ? slash + 1 : fn);
    header_footer.setTextWrap(true);   // header_footer はほかの画面と共用（既定に戻す）
  } else if (demo) {
    // デモはこの画面を開いていても止まらない（止めるのはリプレイだけ。replay_set_paused）。
    header_footer.setTextColor(COLOR_RED, COLOR_WHITE);
    header_footer.printf("NOW: DEMO %s", get_demo_site_name(get_demo_site()));
  } else {
    header_footer.setTextColor(COLOR_GREEN, COLOR_WHITE);
    header_footer.print("NOW: normal GNSS");
  }
  header_footer.pushSprite(0, SCREEN_HEIGHT - 40);
}






// フラッシュ（ROM）に書き込まれた地図ポリゴンと SD から読み込んだ追加マップの一覧を表示する。
// "MAPLIST FLSH:N/SD:M (page/total)" 形式でヘッダーに表示。
// フラッシュマップはページ 0 に全表示、SD マップは 30 エントリ / ページでページング表示。
// MAPLIST の 1 ページに入る行数。
// backscreen(240px) を y=40 に貼るので、10px/行で 24 行が上限。
// 以前は 30 行想定で、SD 地図が増えると下がはみ出して切れていた。
#define MAPLIST_ROWS 24
#define MAPLIST_COURSE_ROWS 6   // ページ 0 のコース座標（"COURSE ..." の見出し + PLA/NPIL/SPIL/1KM/TAKE）

// ページ 0 の先頭に出す OSM 内訳が何行になるかを返す。
// 実際の描画（下の draw_maplist_mode）と同じ数え方をすること。
// 固定値にすると、収録クラス数が変わったときに枠計算とズレる。
static int maplist_osm_rows() {
  int cls = 0;
  for (int c = 0; c < VM_CLASS_COUNT; c++) if (vm_class_points[c] != 0) cls++;
  return 2                            // 日付 + 合計
       + (VM_LOD_COUNT + 1) / 2       // LOD は 2 個ずつ 1 行
       + 1                            // "pts x1000:" の見出し
       + (cls + 2) / 3;               // クラスは 3 個ずつ 1 行
}

// 地図一覧の先頭の 2 ページ: 内蔵地図の収録範囲の絵（2026-11-14〜）。
//   1 ページ目は日本全体、2 ページ目は飛行エリアに寄せて番号付き。絵は src/vectormap.cpp の draw_vectormap_coverage()。
//   下端（y=280〜319）に色の意味と、番号とエリアの名前の対応を出す。
#define MAPLIST_COVER_PAGES 2
static void draw_maplist_coverage(bool zoom) {
  draw_vectormap_coverage(zoom);
  backscreen.loadFont(AA_FONT_SMALL);   // 地図用フォントに戻す（この関数の呼び出し側の約束）
  backscreen.pushSprite(0, 40);

  // 凡例（内蔵フォント 6x8。1 行 40 文字まで）
  tft.fillRect(0, SCREEN_HEIGHT - 40, SCREEN_WIDTH, 40, COLOR_WHITE);
  tft.unloadFont();
  tft.setTextSize(1);
  int y = SCREEN_HEIGHT - 39;
  tft.setCursor(1, y);
  tft.setTextColor(COLOR_RED, COLOR_WHITE);    tft.print("RED:max zoom ");
  tft.setTextColor(COLOR_ORANGE, COLOR_WHITE); tft.print("ORG:near ");
  tft.setTextColor(COLOR_BLUE, COLOR_WHITE);   tft.print("BLUE:region");
  tft.setTextColor(COLOR_BLACK, COLOR_WHITE);
  for (uint16_t k = 0; k < vm_lod_cover_n[0]; k++) {
    if (k % 3 == 0) { y += 9; tft.setCursor(1, y); }
    char item[16];
    snprintf(item, sizeof(item), "%u %-10s", (unsigned)(k + 1), vm_cover_name[vm_lod_cover_first[0] + k]);
    tft.print(item);
    if (y > SCREEN_HEIGHT - 9) break;   // 入りきらない分は出さない（エリアが 12 を越えたとき）
  }
  tft.loadFont(AA_FONT_SMALL);
}

void draw_maplist_mode(int maplist_page) {

  mapdata** mapdatas = flashmaps;   // navdata.cpp の共有配列（draw_FlashMaps と同じもの）
  int sizeof_mapflash = flashmap_count;

  // ページ 0 の固定の行（OSM の内訳・コース座標・フラッシュ地図）。SD 地図はその後ろから詰める。
  // ★ コース座標の 6 行も数えること。1.04 まで抜けていて、ページ 0 の SD 地図が 6 行ぶん画面の下へ
  //   はみ出し、2 ページ目はその 6 件を飛ばして始まっていた。
  const int page0_rows = maplist_osm_rows() + MAPLIST_COURSE_ROWS + sizeof_mapflash;
  int listpages = (page0_rows + mapdata_count + MAPLIST_ROWS - 1) / MAPLIST_ROWS;
  if (listpages < 1) listpages = 1;
  // ★ 先頭の MAPLIST_COVER_PAGES ページは、内蔵地図の収録範囲の絵（2026-11-14〜）。一覧のページはその後ろ
  const int pagetotal = listpages + MAPLIST_COVER_PAGES;
  const int pageshow  = maplist_page % pagetotal;   // 画面に出すページ（0 から）
  int pagenow = pageshow - MAPLIST_COVER_PAGES;     // 一覧のページ（0 から。絵のページでは負）

  // ヘッダー: スプライト経由で描画（tft 直接描画によるちかちかを防ぐ）
  header_footer.fillScreen(COLOR_WHITE);
  header_font_detail();   // 見出しは AA_FONT_SMALL（display_tft.h）
  header_footer.setCursor(1, 11);  // +10px（variodetail と同じオフセット）
  if (pagenow < 0)
    header_footer.printf("MAP COVERAGE %s (%d/%d)", pageshow == 0 ? "JAPAN" : "AREAS", pageshow + 1, pagetotal);
  else
    header_footer.printf("MAPLIST FLSH:%d/SD:%d (%d/%d)", sizeof_mapflash, mapdata_count, pageshow + 1, pagetotal);
  header_footer.pushSprite(0, -10);  // 10px 上にずらして底辺を y=39 に合わせる

  if (pagenow < 0) {
    draw_maplist_coverage(pageshow == 1);
    return;
  }

  // コンテンツ: backscreen スプライト経由で描画
  backscreen.fillScreen(COLOR_WHITE);
  backscreen.unloadFont();
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  int posy = 0;
  backscreen.setCursor(1, posy);

  if (pagenow == 0) {
    // ---- 内蔵ベクタ地図（OpenStreetMap 由来）の内訳 ----
    // どの範囲がどれだけの容量で入っているかを実機で確認できるようにする。
    // 数値は vectormap_data.cpp が生成時に埋め込んだもの。
    backscreen.setTextColor(COLOR_BLUE, COLOR_WHITE);
    backscreen.printf("OSM(ODbL) %s", vm_data_source_date);
    posy += 10; backscreen.setCursor(1, posy);
    backscreen.printf(" total %luKB / %u tiles",
                      (unsigned long)(vm_blob_size / 1024), vm_tile_count);
    posy += 10; backscreen.setCursor(1, posy);
    // LOD ごとに「使用する最小 scale・タイル数・容量」を 2 行に詰めて出す
    for (int l = 0; l < VM_LOD_COUNT; l += 2) {
      for (int k = l; k < l + 2 && k < VM_LOD_COUNT; k++) {
        if (vm_lod_min_scale[k] > 0)
          backscreen.printf(" L%d>%.3g %ut %luK", k, vm_lod_min_scale[k],
                            vm_lod_tiles[k], (unsigned long)(vm_lod_bytes[k] / 1024));
        else
          backscreen.printf(" L%d all %ut %luK", k,
                            vm_lod_tiles[k], (unsigned long)(vm_lod_bytes[k] / 1024));
      }
      posy += 10; backscreen.setCursor(1, posy);
    }
    // 地物クラス別の点数（千点単位。点が多いほどその地物が細かい）。
    // 画面幅は 240px = 約 40 文字しかないので、クラス名は 4 文字に切って 3 個ずつ折り返す。
    backscreen.print(" pts x1000:");
    posy += 10; backscreen.setCursor(1, posy);
    int printed = 0;
    for (int c = 0; c < VM_CLASS_COUNT; c++) {
      if (vm_class_points[c] == 0) continue;   // 収録していないクラスは出さない
      backscreen.printf(" %.4s%lu", vm_class_names[c], (unsigned long)(vm_class_points[c] / 1000));
      if (++printed % 3 == 0) { posy += 10; backscreen.setCursor(1, posy); }
    }
    if (printed % 3 != 0) { posy += 10; backscreen.setCursor(1, posy); }

    // ---- コース座標（パイロン等）----
    // SD の override_pilon_coordinate.csv で上書きできるので、実際に使われている
    // 値をここで確認できるようにする。上書きが効いていれば見出しが OVERRIDE になる。
    backscreen.setTextColor(pilon_override_loaded ? COLOR_MAGENTA : COLOR_GRAY, COLOR_WHITE);
    backscreen.printf("COURSE %s", pilon_override_loaded ? "SD OVERRIDE" : "built-in");
    posy += 10; backscreen.setCursor(1, posy);
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    {
      const struct { const char* n; double la, lo; } pts[] = {
        { "PLA ", pla_lat,         pla_lon         },
        { "NPIL", pilon_north_lat, pilon_north_lon },
        { "SPIL", pilon_south_lat, pilon_south_lon },
        { "1KM ", pilon_1km_lat,   pilon_1km_lon   },
        { "TAKE", takeshima_lat_v, takeshima_lon_v },
      };
      static_assert(sizeof(pts)/sizeof(pts[0]) + 1 == MAPLIST_COURSE_ROWS,
                    "MAPLIST_COURSE_ROWS は見出し 1 行 + pts[] の点の数");
      for (unsigned i = 0; i < sizeof(pts)/sizeof(pts[0]); i++) {
        backscreen.printf(" %s %10.6f,%11.6f", pts[i].n, pts[i].la, pts[i].lo);
        posy += 10; backscreen.setCursor(1, posy);
      }
    }

    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);

    for (int i = 0; i < sizeof_mapflash; i++) {
      backscreen.printf("FLSH %d: %s,%4.2f,%4.2f,%d", mapdatas[i]->id, mapdatas[i]->name, mapdatas[i]->cords[0][0], mapdatas[i]->cords[0][1], mapdatas[i]->size);
      posy += 10;
      backscreen.setCursor(1, posy);
    }
  }

  // このページに表示する SD 地図の範囲を決める（sd_start_index 以上 sd_end_index 未満）。
  // 終端を決めずに mapdata_count まで回すと、どのページでも残り全件を描いてしまい
  // ページを送っても同じ内容が続いて見える（添字自体は範囲内なので表示上の問題のみ）。
  int sd_start_index = 0;
  int sd_rows = MAPLIST_ROWS;
  if (pagenow > 0) {
    sd_start_index = MAPLIST_ROWS * pagenow - page0_rows;
    if (sd_start_index < 0) sd_start_index = 0;
  } else {
    sd_rows = MAPLIST_ROWS - page0_rows;  // ページ 0 は OSM 内訳・コース座標・フラッシュ地図の分だけ枠が減る
    if (sd_rows < 0) sd_rows = 0;
  }
  int sd_end_index = sd_start_index + sd_rows;
  if (sd_end_index > mapdata_count) {
    sd_end_index = mapdata_count;
  }

  for (int i = sd_start_index; i < sd_end_index; i++) {
    if (extramaps[i].size <= 1) {
      continue;
    }
    double lon1 = extramaps[i].cords[0][0];
    double lat1 = extramaps[i].cords[0][1];
    char name_firstchar = extramaps[i].name[0];

    backscreen.printf("SD %d:%s,%4.2f,%4.2f,%d,%c", i, extramaps[i].name, lat1, lon1, extramaps[i].size, name_firstchar);
    posy += 10;
    backscreen.setCursor(1, posy);
  }

  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.pushSprite(0, 40);  // ヘッダー底辺(y=39)の直下から描画
  // ★ 下端（y=280〜319）を消す（2026-11-13、BUG-86）。この画面は設定画面の "Map data detail >" から画面を消さずに入るので、
  //   消さないと設定画面のフッター（FreeHeap / VEML / BL）が止まったまま残る（draw_wireless()・draw_chscan() と同じ）。
  tft.fillRect(0, SCREEN_HEIGHT - 40, SCREEN_WIDTH, 40, COLOR_WHITE);
}




// CPU 温度の判定しきい値 [℃]
#define CPU_TEMP_WARN_C 50.0f  // これを超えるとオレンジ（要注意）
#define CPU_TEMP_HOT_C  55.0f  // これを超えると赤（高温）

// 電池電圧 → 残量 [%]。BAT_ZERO_VOLTAGE を 0%、BAT_FULL_VOLTAGE を 100% とする単純な線形。
// 充電直後でも高輝度モードでは 4.2V を切るので 100% に届かないことがあるが、正常。
int battery_percent(float v) {
  return constrain((int)((v - BAT_ZERO_VOLTAGE) /
                         (BAT_FULL_VOLTAGE - BAT_ZERO_VOLTAGE) * 100.0f), 0, 100);
}

// 電池電圧 → 表示色。
//   BAT_LOW_VOLTAGE 以下 : 赤（残量警告）
//   BAT_HALF_VOLTAGE 未満: マゼンタ（50%未満）
//   それ以上             : 緑
uint16_t battery_color(float v) {
  if (v <= BAT_LOW_VOLTAGE)  return COLOR_RED;
  if (v <  BAT_HALF_VOLTAGE) return COLOR_MAGENTA;
  return COLOR_GREEN;
}

// 残量 [%] で見る電池の低下と表示色。受信機が送信機の電池（無線では % が届く。lora_link/link_proto.h の LINK_BATT_*）に使う。
// 境目は battery_color() の電圧を battery_percent() で % にしたもの（定数は settings.h の電圧だけ）。
// ★ マゼンタ（BAT_HALF_VOLTAGE = 50% 未満）は電圧で見る送信機とぴったり合う。赤（BAT_LOW_VOLTAGE = 3.5V 以下）は
//   13.3% なので「13% 以下」になり、3.500〜3.505V の間だけ送信機より先に赤くなる（13% は 3.4975〜3.505V のため）。
bool battery_low_pct(int pct) {
  return pct <= battery_percent(BAT_LOW_VOLTAGE);
}
uint16_t battery_color_pct(int pct) {
  if (battery_low_pct(pct))                   return COLOR_RED;
  if (pct < battery_percent(BAT_HALF_VOLTAGE)) return COLOR_MAGENTA;
  return COLOR_GREEN;
}

// 設定画面フッターの電池アイコン色を返す。
// NAV 画面ヘッダーのバッテリー残量表示（draw_footer 内）と同じ配色に合わせている:
//   電源経路の異常 / 過放電ラッチ済み（起動時） / 高温充電 : 赤
//   SW OFF のまま USB    : 暗い橙（v7.1。満充電にならない）
//   USB 充電中           : 青（充電中） / 緑（FULL 満充電）
//   BAT_LOW_VOLTAGE 以下 : 赤（残量警告）
//   BAT_HALF_VOLTAGE 未満: マゼンタ（50%未満）
//   それ以上             : 緑
// ★ 分岐の順と条件はフッターの文言（draw_setting_mode() の電池の行）と同じにすること。
uint16_t battery_status_color() {
  if (power_fault_active() || power_overdischarge_boot_latched() || power_charge_hot_active())
    return COLOR_RED;
  if ((power_sw_off_on_usb() || power_charge_replug_needed()) && !replay_voltage_active())
    return COLOR_DARKORANGE;
  if (usb_power_present() && !replay_voltage_active())
    return (power_charging_percent() >= 100) ? COLOR_GREEN : COLOR_BLUE;
  return battery_color(get_display_voltage());
}

// 設定画面フッターの CPU 温度アイコン色を返す。
uint16_t cpu_temp_status_color(float cpu_temp) {
  if (cpu_temp >= CPU_TEMP_HOT_C)
    return COLOR_RED;
  else if (cpu_temp >= CPU_TEMP_WARN_C)
    return COLOR_ORANGE;
  else
    return COLOR_GREEN;
}

// 設定画面を描画する（screen_mode == MODE_SETTING 時）。
// selectedLine: 現在値が変更中の行（ダイヤルを押している間）→ 赤色表示。
// cursorLine  : カーソル位置の行 → マゼンタ色表示。その他は黒。
// menu_settings[].getLabel() で現在の設定値を含むラベル文字列を取得して表示する。
// iconColor() が返す色の丸アイコンを各行の右端に描画する（NULL の場合は描画しない）。
// フッターにはバッテリー残量推定・CPU 温度・空きヒープ（デバッグビルド時のみ）を表示し、
// 電池・CPU 温度の行にはメニューと同じ丸アイコンを右寄せで表示する。
void draw_setting_mode(int selectedLine, int cursorLine) {
  // 行間 16px。項目数 × separation が backscreen の高さ (BACKSCREEN_SIZE=240) を超えると
  // 最終行（Save & Exit）が表示されなくなるため、項目を増やす場合はここも調整すること。
  // 現在の有効項目は 15（2026-11-05: AUTO Brightness を足し、REPLAY と DEMO を 1 行にまとめた）。
  //   15 x 16 = 240px でちょうど満杯。**これ以上は 1 行も足せない**（足すなら行間を詰める）。
  //   src/button.cpp の static_assert が 16 行目を足した時点でビルドを止める。
  const int separation = 16;
  tft.loadFont(AA_FONT_SMALL);
  // 背景色に COLOR_WHITE を指定して、前回のタイトルを上書き消去しながら描く。
  tft.setCursor(5, 5);
  tft.setTextSize(2);
  tft.setTextColor(COLOR_BLUE, COLOR_WHITE);
  tft.print("SETTINGS");
  // タイトルで上げたテキストサイズを戻す。tft は他画面と共有しているので、
  // 2 のまま抜けると次にサイズを設定せずに描く箇所が巻き添えになる。
  tft.setTextSize(1);

  // ---- 本番前チェック（readiness.cpp）。タイトルの右 ----
  // そろっていれば緑の READY、欠けていれば赤の NOT READY と、足りない項目の短い名前。
  // 受信機には RX / TX CFG の確認を出す。リプレイ・デモは対象外。
  // ★ 長さが変わるので、毎回この領域を消してから描く。
  // ★ 項目の行は内蔵フォント（6px/文字）。120px に 20 文字まで。入りきらない名前は
  //   readiness_format_missing() が落とす（途中で切れた名前は出さない）。
  {
    const int rx = 112;
    tft.fillRect(rx, 0, SCREEN_WIDTH - rx, 29, COLOR_WHITE);
    if (readiness_receiver()) {
      const uint16_t local = readiness_missing();
      bool known;
      const uint16_t tx = readiness_sender_settings(known);
      char items[64];
      tft.unloadFont();
      tft.setTextSize(1);
      tft.setTextColor(local ? COLOR_RED : COLOR_GREEN, COLOR_WHITE);
      readiness_format_missing(local, items, sizeof items);
      tft.setCursor(rx, 0);
      tft.printf("RX: %s", local ? items : "OK");
      tft.setTextColor(!known ? COLOR_GRAY : tx ? COLOR_RED : COLOR_GREEN, COLOR_WHITE);
      tft.setCursor(rx, 10);
      tft.print("TX CFG:");
      readiness_format_missing(tx, items, sizeof items);
      tft.setCursor(rx, 20);
      tft.print(!known ? "WAIT" : tx ? items : "OK");
      tft.loadFont(AA_FONT_SMALL);
    } else if (readiness_applicable()) {
      const uint16_t m = readiness_missing();
      if (m == 0) {
        tft.setTextColor(COLOR_GREEN, COLOR_WHITE);
        tft.setCursor(rx + 8, 8);
        tft.print("READY");
      } else {
        tft.setTextColor(COLOR_RED, COLOR_WHITE);
        tft.setCursor(rx + 8, 0);
        tft.print("NOT READY");
        char items[21];
        readiness_format_missing(m, items, sizeof items);
        tft.unloadFont();
        tft.setTextSize(1);
        tft.setTextColor(COLOR_DARKORANGE, COLOR_WHITE);
        tft.setCursor(rx + 8, 18);
        tft.print(items);
        tft.loadFont(AA_FONT_SMALL);   // この関数の残りと次の画面のために戻す
      }
    }
  }
  tft.setTextColor(COLOR_BLACK);
  backscreen.fillScreen(COLOR_WHITE);
  backscreen.loadFont(AA_FONT_SMALL);  // variodetail から戻った時に unloadFont() されている場合があるため明示的にロード

  for (int i = 0; i < setting_size; ++i) {
    uint16_t col = COLOR_BLACK;
    if (cursorLine == i) {
      col = (selectedLine == i) ? COLOR_RED : COLOR_MAGENTA;
    }
    const std::string label = menu_settings[i].getLabel(selectedLine == i);
    // Save & Exit だけは中央寄せ（設定の行と見分けやすくするため）。他は左寄せ x=10。
    int lx = 10;
    if (menu_settings[i].id == SETTING_EXIT)
      lx = (SCREEN_WIDTH - backscreen.textWidth(label.c_str())) / 2;
    backscreen.setCursor(lx, i * separation);
    backscreen.setTextColor(col,COLOR_WHITE);

    if (menu_settings[i].iconColor != nullptr) {
      const int c  = menu_settings[i].iconColor();
      const int iy = i * separation + 7;
      // ★ MENU_ICON_HYPHEN は「この機体では評価できない」。丸を出さずハイフンにする
      //   （理由は src/button.h の定義のところ）。グレー（get_imu_ok()==false の行や
      //   無線 OFF の「対象外」）と同じ、太いグレーのハイフンで描く。
      draw_status_mark(backscreen, SCREEN_WIDTH - 7, iy, 5,
                       (c == MENU_ICON_HYPHEN) ? COLOR_GRAY : (uint16_t)c);
    }

    backscreen.print(label.c_str());

    // 行の後ろに添える注記（受信モードの Map scale の行の送信機の縮尺 " (S: 18km)" など）。
    // ラベルの続きに、注記の色で描く。何を出すか・何色かは src/button.cpp の menu_setting_note()。
    char note[20];
    int  note_col = COLOR_BLACK;
    if (menu_setting_note(menu_settings[i].id, note, sizeof note, &note_col)) {
      backscreen.setTextColor((uint16_t)note_col, COLOR_WHITE);
      backscreen.print(note);
    }
  }
  backscreen.pushSprite(0,30);

  header_footer.unloadFont();
  header_footer.fillScreen(COLOR_WHITE);

  header_footer.setTextSize(1);


  header_footer.setCursor(2, 5);
  header_footer.setTextColor(COLOR_GRAY);
  if (power_fault_active()) {
    header_footer.setTextColor(COLOR_RED);
    header_footer.print("POWER FAULT! " POWER_FAULT_ACTION_TEXT);
  } else if (power_overdischarge_boot_latched()) {
    // 電池単体で起動時の過放電警告をボタンで抜けた後の設定画面表示（フライト中の初発では出さない）。
    // 自機の電池に対する安全警告なので、リプレイ中でも実測の get_input_voltage() を出す。
    header_footer.setTextColor(COLOR_RED);
    // ★ SW OFF のまま USB で動いているあいだは電池電圧が読めない（0V になる。CLAUDE.md・power.h）
    if (power_sw_off_on_usb()) header_footer.print("Battery: OVER-DISCHARGED (SW OFF)");
    else header_footer.printf("Battery: OVER-DISCHARGED (%.2fV)", get_input_voltage());
  } else if (power_charge_hot_active()) {
    header_footer.setTextColor(COLOR_RED);
    header_footer.printf("Battery: TOO HOT TO CHARGE (%.0fC)", power_charge_hot_temp());
  } else if (power_sw_off_on_usb() && !replay_voltage_active()) {
    // v7.1: 電池は SW で切り離されていて電圧は読めない（power.h）。このままでは満充電にならない
    header_footer.setTextColor(COLOR_DARKORANGE);
    header_footer.print("Battery: SW OFF - turn ON to charge");
  } else if (power_charge_replug_needed() && !replay_voltage_active()) {
    // USB のまま SW が入った。USB を挿し直すまで充電されないことがある（power.cpp の sw_off_tick()）
    header_footer.setTextColor(COLOR_DARKORANGE);
    header_footer.print("Battery: replug USB to charge");
  } else if (usb_power_present() && !replay_voltage_active()) {
    // USB 充電中: 推定残量 % と残り時間を表示（docs/pons_charge_estimation.md）
    const int chg_pct = power_charging_percent();
    const int rem_min = power_charging_remaining_min();
    if (chg_pct >= 100) {
      header_footer.setTextColor(COLOR_GREEN);
      header_footer.printf("Charging: FULL 100%% (%.2fV)", get_display_voltage());
    } else {
      header_footer.setTextColor(COLOR_BLUE);
      if (rem_min >= 60) {
        header_footer.printf("Charging: %d%% (%dh %dm to FULL)",
                             chg_pct, rem_min / 60, rem_min % 60);
      } else {
        header_footer.printf("Charging: %d%% (%dm to FULL)",
                             chg_pct, rem_min);
      }
    }
  }else{
    double input_voltage = get_display_voltage();
    // 電圧の上下限は settings.h の 1 か所に置く（battery_percent() と同じ基準）。
    int battery_minutes = max(0.0, (input_voltage - BAT_ZERO_VOLTAGE) /
                                   (BAT_FULL_VOLTAGE - BAT_ZERO_VOLTAGE) *
                                   BAT_FULL_RUNTIME_MIN);
    header_footer.printf("Battery Time:Approx. %dh %dm (%.2fV)",battery_minutes/60,((int)(battery_minutes%60)/10)*10, input_voltage);
  }
  // 電池の状態マーク（メニュー項目と同じ x 位置・大きさで右寄せ）
  draw_status_mark(header_footer, SCREEN_WIDTH-7, 9, 5, battery_status_color());

  header_footer.setCursor(2, 18);
  {
    float cpu_temp = analogReadTemp();
    header_footer.setTextColor(cpu_temp >= CPU_TEMP_HOT_C ? COLOR_RED : COLOR_GRAY);
    header_footer.printf("CPU %.1fC", cpu_temp);
    if (get_airdata_ok()) {
      float sensor_temp = get_airdata_temperature();
      // 赤にする温度は高温充電の警告（power.cpp）と同じ定数を見る。数字を書き写さないこと
      // （片方だけ変えると「赤なのに警告が出ない」「警告なのに灰色」が起きる）。
      header_footer.setTextColor(sensor_temp >= CHARGE_HOT_C ? COLOR_RED : COLOR_GRAY);
      header_footer.printf("  Sensor %.1fC", sensor_temp);
    }
    // CPU 温度の状態マーク（電池のマークの真下）
    draw_status_mark(header_footer, SCREEN_WIDTH-7, 22, 5, cpu_temp_status_color(cpu_temp));
  }

  #ifndef RELEASE
  header_footer.setCursor(145, 18);
  header_footer.printf("FreeHeap %d%% ",rp2040.getFreeHeap()*100/rp2040.getTotalHeap());
  #endif

  // ---- 照度センサー（VEML7700）と、いまの明るさの決まり（3 行目）----
  // 例: "VEML 123lx  BL 35% AUTO"。決まりの名前は backlight_mode_label()（backlight.h）。
  // ★ 内蔵フォント 6px/文字で、いちばん長い "VEML 9999lx  BL 100% SW BRIGHT SAVER2" が 224px。
  //   右端の丸（x=228〜）にかかるので、文言を足すときは数え直すこと。
  //   照度は明るい所で 120000 lx まで出る（backlight.cpp の VEML_CONF_LO）ので、1 万以上は
  //   "VEML 21klx" と k で出して桁を増やさない（"VEML 121klx" でも 11 文字）。
  // ★ フッターは画面の下 40px しか見えない（50px のスプライトを y=280 に置いている）。
  //   この行（y=30..37）と丸（y=29..39）が最後に入る位置。
  header_footer.setCursor(2, 30);
  {
    const bool  als = backlight_als_ok();
    const float lux = backlight_get_lux();
    header_footer.setTextColor(als ? COLOR_GRAY : COLOR_RED);
    if (!als)              header_footer.print("VEML NG");
    else if (lux < 0.0f)   header_footer.print("VEML --lx");
    else if (lux < 10.0f)  header_footer.printf("VEML %.1flx", lux);
    else if (lux < 9999.5f) header_footer.printf("VEML %.0flx", lux);
    else                   header_footer.printf("VEML %.0fklx", lux / 1000.0f);
    header_footer.setTextColor(COLOR_GRAY);
    const BacklightSaver sv = backlight_get_saver();
    header_footer.printf("  BL %d%% %s%s", backlight_get_duty_pct(), backlight_mode_label(),
                         (sv == BL_SAVER_CRIT) ? " SAVER2" : (sv == BL_SAVER_LOW) ? " SAVER" : "");
    draw_status_mark(header_footer, SCREEN_WIDTH-7, 34, 5, als ? COLOR_GREEN : COLOR_RED);
  }

  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.pushSprite(0,SCREEN_HEIGHT-40);
}

// ============================================================
// 過放電（3.0V 未満）ラッチの全画面警告・完全ロック描画と解除完了通知
// ============================================================
// スプライト 3 分割（header_footer 0..49 / backscreen 50..289 / header_footer 290..319）で
// 240×320 全画面をちらつき無く更新する。
// ★ 警報音は描画関数の中では鳴らさない（power.cpp の overdischarge_tick が担当）。
// ★ 抜ける前に backscreen / header_footer とも AA_FONT_SMALL・黒字白背景へ戻すこと。
static void print_centered_aa(TFT_eSprite& sp, int y, const char* s) {
  int x = (SCREEN_WIDTH - sp.textWidth(s)) / 2;
  if (x < 2) x = 2;
  sp.setCursor(x, y);
  sp.print(s);
}

void draw_overdischarge_warning_screen(bool usb_locked, bool can_dismiss) {
  // ---- 1. 上段ヘッダー (y = 0..49) ----
  header_footer.fillScreen(COLOR_RED);
  header_footer.setTextWrap(false);
  header_footer.unloadFont();
  header_footer.setTextSize(2);
  header_footer.setTextColor(COLOR_WHITE, COLOR_RED);
  header_footer.setCursor((SCREEN_WIDTH - 16 * 12) / 2, 6);
  header_footer.print("DO NOT CHARGE !!");

  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextSize(1);
  header_footer.setTextColor(COLOR_YELLOW, COLOR_RED);
  print_centered_aa(header_footer, 28, "BATTERY OVER-DISCHARGED");
  header_footer.drawFastHLine(0, 49, SCREEN_WIDTH, COLOR_WHITE);
  header_footer.pushSprite(0, 0);

  // ---- 2. 中央ボディ (y = 50..289, 240x240) ----
  backscreen.fillScreen(COLOR_BLACK);
  backscreen.setTextWrap(false);
  backscreen.drawRect(0, 0, SCREEN_WIDTH, BACKSCREEN_SIZE, COLOR_RED);
  backscreen.drawRect(1, 1, SCREEN_WIDTH - 2, BACKSCREEN_SIZE - 2, COLOR_RED);

  if (usb_locked) {
    // USB 接続中（完全ロック）: 赤／黄反転点滅で即座に USB を抜かせる
    const bool inv = blink_1s();
    const uint16_t box_bg = inv ? COLOR_YELLOW : COLOR_RED;
    const uint16_t box_fg = inv ? COLOR_BLACK  : COLOR_WHITE;
    backscreen.fillRect(6, 8, SCREEN_WIDTH - 12, 52, box_bg);
    backscreen.drawRect(6, 8, SCREEN_WIDTH - 12, 52, COLOR_WHITE);
    backscreen.loadFont(AA_FONT_SMALL);
    backscreen.setTextSize(1);
    backscreen.setTextColor(box_fg, box_bg);
    print_centered_aa(backscreen, 14, "UNPLUG USB IMMEDIATELY!");

    backscreen.unloadFont();
    backscreen.setTextSize(1);
    backscreen.setTextColor(box_fg, box_bg);
    // v7.1 は SW OFF なら充電されないが、SW を入れた瞬間に始まる（SW OFF のままでもロックする理由）
    backscreen.setCursor((SCREEN_WIDTH - 27 * 6) / 2, 40);
    backscreen.print("* USB charges when SW is ON");
  } else {
    // 電池単体: 充電禁止を警告しつつ、ボタンでナビ画面へ進める案内を出す
    backscreen.fillRect(6, 8, SCREEN_WIDTH - 12, 52, COLOR_BLACK);
    backscreen.drawRect(6, 8, SCREEN_WIDTH - 12, 52, COLOR_YELLOW);
    backscreen.drawRect(7, 9, SCREEN_WIDTH - 14, 50, COLOR_YELLOW);
    backscreen.loadFont(AA_FONT_SMALL);
    backscreen.setTextSize(1);
    backscreen.setTextColor(COLOR_YELLOW, COLOR_BLACK);
    print_centered_aa(backscreen, 14, "DO NOT PLUG IN USB !!");

    backscreen.unloadFont();
    backscreen.setTextSize(1);
    backscreen.setTextColor(COLOR_WHITE, COLOR_BLACK);
    backscreen.setCursor((SCREEN_WIDTH - 31 * 6) / 2, 40);
    backscreen.print("Battery-only mode (no charging)");
  }

  // 理由と開発者連絡案内（詳細なしの "Contact developer." 固定表記）
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_WHITE, COLOR_BLACK);
  backscreen.setCursor(10, 68);
  backscreen.print("Battery dropped below 3.0V.");

  backscreen.setTextColor(COLOR_RED, COLOR_BLACK);
  backscreen.setCursor(10, 88);
  backscreen.print("Charging may cause FIRE.");

  backscreen.setTextColor(COLOR_CYAN, COLOR_BLACK);
  backscreen.setCursor(10, 114);
  backscreen.print("Contact developer.");

  // 診断スナップショット（スマホで撮影して送るだけで状況が分かるようにする）
  backscreen.drawFastHLine(8, 142, SCREEN_WIDTH - 16, COLOR_GRAY);
  backscreen.unloadFont();
  backscreen.setTextSize(1);

  BattLatchRecord rec = {};
  power_get_overdischarge_record(&rec);

  backscreen.setTextColor(COLOR_BRIGHTGRAY, COLOR_BLACK);
  backscreen.setCursor(10, 148);
  backscreen.print("--- Diagnostic Info ---");

  backscreen.setTextColor(COLOR_WHITE, COLOR_BLACK);
  backscreen.setCursor(10, 162);
  backscreen.printf("Recorded : %.2fV  (events:%u%s)",
                    rec.min_volt_mv / 1000.0f,
                    (unsigned)rec.event_count,
                    (rec.flags & BATT_LATCH_FLAG_MOVING) ? " FLY" : "");

  // 3.0V を割ったあと電池だけで動いていた間の一番低い電圧（SD の BATT_MIN_FILE。2026-12-01〜）。解除の判断の材料
  backscreen.setCursor(10, 176);
  {
    uint16_t min_mv = 0;
    if (power_batt_min_mv(&min_mv)) {
      backscreen.setTextColor(min_mv <= BATT_MIN_DANGER_MV ? COLOR_RED : COLOR_WHITE, COLOR_BLACK);
      backscreen.printf("Lowest   : %.2fV%s", min_mv / 1000.0f, min_mv <= BATT_MIN_DANGER_MV ? "  DO NOT UNLOCK" : "");
    } else {
      backscreen.setTextColor(COLOR_BRIGHTGRAY, COLOR_BLACK);
      backscreen.print("Lowest   : unknown (no SD record)");
    }
    backscreen.setTextColor(COLOR_WHITE, COLOR_BLACK);
  }

  backscreen.setCursor(10, 190);
  if ((rec.flags & BATT_LATCH_FLAG_JST_VALID) && rec.date_yyyymmdd > 0) {
    const unsigned long d = rec.date_yyyymmdd;
    const unsigned long t = rec.time_hhmmss;
    backscreen.printf("When     : %04lu-%02lu-%02lu %02lu:%02lu:%02lu JST",
                      d / 10000UL, (d / 100UL) % 100UL, d % 100UL,
                      t / 10000UL, (t / 100UL) % 100UL, t % 100UL);
  } else {
    const unsigned long s = rec.uptime_sec;
    backscreen.printf("When     : Uptime %02lu:%02lu:%02lu (no fix)",
                      s / 3600UL, (s / 60UL) % 60UL, s % 60UL);
  }

  backscreen.setCursor(10, 204);
  if (usb_locked) {
    backscreen.setTextColor(COLOR_YELLOW, COLOR_BLACK);
    backscreen.printf("Now      : VBUS %.2fV %s",
                      power_get_vbus_voltage(),
                      power_sw_off_on_usb() ? "(SW OFF+USB!)" : "(USB PLUGGED!)");
  } else if (power_fault_active()) {
    backscreen.setTextColor(COLOR_RED, COLOR_BLACK);
    backscreen.printf("Now      : VBUS %.2fV (PWR FAULT!)", power_get_vbus_voltage());
  } else {
    backscreen.setTextColor(COLOR_WHITE, COLOR_BLACK);
    backscreen.printf("Now      : BATT %.2fV (USB unplugged)", get_input_voltage());
  }

  backscreen.setTextColor(COLOR_GRAY, COLOR_BLACK);
  backscreen.setCursor(10, 220);
  backscreen.printf("SW: %s (%s)  Resets: %u",
                    VERSION_TEXT, BUILDVERSION, (unsigned)rec.reset_count);

  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.pushSprite(0, 50);

  // ---- 3. 下段フッター (y = 290..319, 30px) ----
  const uint16_t fbg = usb_locked ? COLOR_RED : (can_dismiss ? COLOR_BLUE : COLOR_GRAY);
  header_footer.fillScreen(fbg);
  header_footer.drawFastHLine(0, 0, SCREEN_WIDTH, COLOR_WHITE);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextSize(1);
  header_footer.setTextColor(COLOR_WHITE, fbg);
  if (usb_locked) {
    print_centered_aa(header_footer, 7, "LOCKED WHILE USB PLUGGED");
  } else if (can_dismiss) {
    print_centered_aa(header_footer, 7, "PRESS BUTTON TO CONTINUE");
  } else {
    print_centered_aa(header_footer, 7, "PLEASE WAIT...");
  }
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
  header_footer.pushSprite(0, 290);
}

void draw_overdischarge_cleared_screen(bool via_serial) {
  header_footer.fillScreen(COLOR_GREEN);
  header_footer.setTextWrap(false);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextSize(1);
  header_footer.setTextColor(COLOR_WHITE, COLOR_GREEN);
  print_centered_aa(header_footer, 17, "BATTERY LATCH CLEARED");
  header_footer.drawFastHLine(0, 49, SCREEN_WIDTH, COLOR_BLACK);
  header_footer.pushSprite(0, 0);

  backscreen.fillScreen(COLOR_WHITE);
  backscreen.setTextWrap(false);
  backscreen.drawRect(4, 4, SCREEN_WIDTH - 8, BACKSCREEN_SIZE - 8, COLOR_GREEN);
  backscreen.drawRect(5, 5, SCREEN_WIDTH - 10, BACKSCREEN_SIZE - 10, COLOR_GREEN);
  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextSize(1);
  backscreen.setTextColor(COLOR_GREEN, COLOR_WHITE);
  print_centered_aa(backscreen, 50, "Over-discharge latch");
  print_centered_aa(backscreen, 72, via_serial ? "was reset via Re:PONS." : "has been reset via SD.");
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  print_centered_aa(backscreen, 112, via_serial ? "Unlocked with password." : "Unlock file auto-deleted.");
  backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
  print_centered_aa(backscreen, 156, "Starting system...");
  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.pushSprite(0, 50);

  header_footer.fillScreen(COLOR_GREEN);
  header_footer.drawFastHLine(0, 0, SCREEN_WIDTH, COLOR_BLACK);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextSize(1);
  header_footer.setTextColor(COLOR_WHITE, COLOR_GREEN);
  print_centered_aa(header_footer, 7, "UNLOCK OK");
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
  header_footer.pushSprite(0, 290);
}

// PC接続・Web Serial データ転送画面
// SD の整理（Re:PONS の「🧹 SD の整理」。mysd.cpp）の番号が出ている間は、その番号を大きく出す。機体・予備機・ボートは
// 同じパスワードなので、つないでいる本体を取り違えたまま消さないよう、Re:PONS ではこの番号を打ってもらう。
void draw_pcconnect(int wipe_code, const char* wipe_msg) {
  header_footer.fillScreen(COLOR_BLUE);
  header_footer.drawFastHLine(0, 39, SCREEN_WIDTH, COLOR_CYAN);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextSize(1);
  header_footer.setTextColor(COLOR_WHITE, COLOR_BLUE);
  print_centered_aa(header_footer, 10, "PONS v7.1 - PC CONNECTED");
  header_footer.pushSprite(0, -10);

  backscreen.fillScreen(COLOR_WHITE);
  backscreen.setTextWrap(false);
  backscreen.drawRect(6, 6, SCREEN_WIDTH - 12, BACKSCREEN_SIZE - 12, COLOR_BLUE);
  backscreen.drawRect(8, 8, SCREEN_WIDTH - 16, BACKSCREEN_SIZE - 16, COLOR_CYAN);

  backscreen.loadFont(AA_FONT_SMALL);
  backscreen.setTextSize(1);
  const bool has_msg = wipe_msg && wipe_msg[0] != '\0';

  if (wipe_code >= 0 && wipe_code <= 9999) {
    backscreen.setTextColor(COLOR_BLUE, COLOR_WHITE);
    print_centered_aa(backscreen, 22, "USB SERIAL LINK ACTIVE");
    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
    print_centered_aa(backscreen, 56, "SD CLEAN-UP CODE");
    // 4 桁を大きく（NM_FONT_LARGE は数字だけを持つ。字送り 37px で 4 桁 148px）
    char digits[8];
    snprintf(digits, sizeof(digits), "%04d", wipe_code);
    backscreen.drawRect(36, 78, SCREEN_WIDTH - 72, 72, COLOR_RED);
    backscreen.drawRect(37, 79, SCREEN_WIDTH - 74, 70, COLOR_RED);
    backscreen.loadFont(NM_FONT_LARGE);
    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
    backscreen.setCursor((SCREEN_WIDTH - backscreen.textWidth(digits)) / 2, 86);
    backscreen.print(digits);
    backscreen.loadFont(AA_FONT_SMALL);   // 小さい字に戻して抜ける（このファイルの約束）
    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    print_centered_aa(backscreen, 160, has_msg ? wipe_msg : "Enter it in Re:PONS (5 min)");
    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
    print_centered_aa(backscreen, 198, "Press Push-SW to Disconnect");
  } else {
    backscreen.setTextColor(COLOR_BLUE, COLOR_WHITE);
    print_centered_aa(backscreen, 30, "USB SERIAL LINK ACTIVE");

    backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
    print_centered_aa(backscreen, 65, "Re:PONS Connected");

    if (has_msg) {
      // SD の整理の結果（"Moved 6 files to trash" など）。次の操作まで出しておく。
      // ★ 「Read-Only」の行の代わりに出す（ファイルを動かしたあとに読み出し専用と言わない）
      backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
      print_centered_aa(backscreen, 95, wipe_msg);
    } else {
      backscreen.setTextColor(COLOR_GREEN, COLOR_WHITE);
      print_centered_aa(backscreen, 95, "SD Card: Read-Only (Protected)");
    }

    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    print_centered_aa(backscreen, 130, "Transferring flight logs via USB...");
    backscreen.setTextColor(COLOR_GRAY, COLOR_WHITE);
    print_centered_aa(backscreen, 155, "Safe to disconnect at any time.");

    backscreen.setTextColor(COLOR_RED, COLOR_WHITE);
    print_centered_aa(backscreen, 195, "Press Push-SW to Disconnect");
  }

  backscreen.setTextColor(COLOR_BLACK, COLOR_WHITE);
  backscreen.pushSprite(0, 40);

  // フッター
  header_footer.fillScreen(COLOR_BLUE);
  header_footer.drawFastHLine(0, 0, SCREEN_WIDTH, COLOR_CYAN);
  header_footer.loadFont(AA_FONT_SMALL);
  header_footer.setTextSize(1);
  header_footer.setTextColor(COLOR_WHITE, COLOR_BLUE);
  print_centered_aa(header_footer, 7, "WEB SERIAL MODE");
  header_footer.setTextColor(COLOR_BLACK, COLOR_WHITE);
  header_footer.pushSprite(0, 280);
}
