// ============================================================
// File    : display_tft.h
// Project : PONS v7 (Pilot Oriented Navigation System for HPA)
// Role    : TFTディスプレイ描画モジュールのヘッダー。
//           画面サイズ・カラー定数・座標構造体・enum定義と、
//           マップ/コンパス/ヘッダー/フッター/設定画面/
//           リプレイ選択画面など全描画関数のプロトタイプ宣言。
//           多角形塗りつぶし・線分クリップなど描画共通部品の宣言も含む。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/11/07
// ============================================================
// ★ この先頭ガードが無いと、mysd.h 経由と直接 include の二重読み込みで
//   関数プロトタイプの再宣言までは黙って通っていたが、enum の再定義は
//   コンパイルエラーになる（BootCheckState 追加時に発覚）。
#ifndef DISPLAY_TFT_H
#define DISPLAY_TFT_H
#include <TFT_eSPI.h> // Hardware-specific library
#include <SPI.h>
#include "settings.h"
#include "src/navdata.h"
#include "tas.h"




#define SCREEN_WIDTH 240
#define HEADERFOOTER_HEIGHT 50
#define SCREEN_HEIGHT 320
#define BACKSCREEN_SIZE 240
// VSI（Vertical Speed Indicator）を合成する backscreen 内の位置と幅。
// ★ **VSI は backscreen の push とは別に、TFT へ直接 push される**
//   （GPS_TFT_map.ino。airdata の更新ごとに上書きして白フリッカーを防ぐため）。
//   つまり x = VSI_X .. VSI_X+VSI_W-1 は **backscreen に描いても後から消される**。
//   受信モードの枠が右辺だけ点滅していたのはこれが原因（draw_link_overlay 参照）。
#define VSI_X 235
#define VSI_W 5

// ※ v6 基板にはバックライト制御線が無いため、輝度調整機能
//    （BRIGHTNESS_SETTING_AVAIL / TFT_BL / PNP_BL / NPN_BL / BL_PWM_FRQ）は
//    v0.947 で削除した。復活させる場合は git 履歴を参照。



#ifndef DISPLAY_TFT_DEFINED
  #define DISPLAY_TFT_DEFINED

  struct cord_tft{
    int x;
    int y;

    // cord_tft は latLonToXY() が返す **backscreen（240x240）内の座標**なので、
    // 判定も backscreen の大きさで行う。以前は SCREEN_HEIGHT(320) と比べていたため、
    // y が 240〜320 の点を「画面内」と判定してから TFT_eSPI 側で捨てていた。
    // 画素は 0〜BACKSCREEN_SIZE-1。BACKSCREEN_SIZE ちょうど（240）は画面の外（2026-11-10 まで中と判定していた）。
    bool isOutsideTft(){
      return x < 0 || x >= BACKSCREEN_SIZE || y < 0 || y >= BACKSCREEN_SIZE;
    }
  };

  // 設定画面のメニュー項目 ID（button.cpp の menu_settings[].id）。
  // 以前は地図画面の各テキストにも ID を振って差分更新していたが（ND_* / COUNTER）、
  // その仕組み（TextManager）ごと v0.947 で廃止したのでメニュー分だけ残っている。
  // SETTING_REPLAY は REPLAY と DEMO をまとめた行（2026-11-05 に DEMO の行を統合して SETTING_DEMOBIWA は廃止）。
  enum text_id{
    SETTING_SETDESTINATION,SETTING_DESTINATIONMODE,SETTING_REPLAY,
    SETTING_UPWARD,SETTING_GNSSDETAIL,SETTING_MAPDETAIL,SETTING_VOLUME,SETTING_VARIO_VOLUME,
    SETTING_EXIT,SETTING_SD_DETAIL,SETTING_VARIO_DETAIL,SETTING_SCALE,SETTING_IMU_DETAIL,
    SETTING_WIRELESS,SETTING_BRIGHTNESS
  };

  #define COLOR_ORANGE TFT_ORANGE
  #define COLOR_WHITE TFT_WHITE
  #define COLOR_BLUE TFT_BLUE
  #define COLOR_GREEN TFT_DARKGREEN
  #define COLOR_RED TFT_RED
  #define COLOR_DARKORANGE TFT_OLIVE
  #define COLOR_MAGENTA TFT_MAGENTA
  #define COLOR_BLACK TFT_BLACK
  #define COLOR_CYAN TFT_CYAN
  //https://rgbcolorpicker.com/565
  #define COLOR_GRAY 0x7bcf
  #define COLOR_BRIGHTGRAY 0xc618
  #define COLOR_LIGHT_BLUE 0x3dbf
  #define COLOR_PINK TFT_PINK
  #define COLOR_YELLOW TFT_YELLOW
  // 風矢印用。白地の地図に重ねるので、濃すぎず薄すぎない彩度の高い色を選ぶ。
  // TFT_PURPLE は暗すぎて判別できなかった。
  #define COLOR_WIND_PURPLE 0xA81F       // RGB(173,0,255) 明るい紫
  // 受信モードでボート自身の位置を示す点。
  // ★ COLOR_GREEN(TFT_DARKGREEN) は**飛行軌跡と同じ色**で、ミラー中の軌跡は
  //   機体のものなので、同じ色にすると軌跡に埋もれて見つけられない。
  //   同じ緑系のまま、明度で分ける。
  #define COLOR_OWNPOS TFT_GREEN         // 明るい緑

  // 受信モードでボート自身の位置を地図に重ねる（ミラー中のみ）
  void draw_own_position_marker(double center_lat, double center_lon, float scale, float up);

  // 電池電圧 → 残量[%] / 表示色。**式と配色はここ 1 か所だけ**に置く。
  //   以前は残量%が 3 か所、色分けが 3 か所に手書きされていて、
  //   受信モードの S/R 表示を足したときにさらに増えた。
  int      battery_percent(float v);
  uint16_t battery_color(float v);
  bool     battery_low_pct(int pct);      // 残量 % で見る電池の低下（受信機の s。境目は BAT_LOW_VOLTAGE の %）
  uint16_t battery_color_pct(int pct);    // 残量 % → 表示色（battery_color() の境目を % にしたもの）

  // GNSS の精度表示を「分からない」にすべきか（ミラー中は hAcc 以外が載っていない）。
  // ★ display_pages.cpp の GNSS DETAIL からも参照するので公開してある。
  bool gnss_acc_unknown();
  const char* gnss_acc_unknown_note();   // "(not on link)" / "(not in log)"
  // 画面に出す速度精度 sAcc [m/s]。ミラー中は機体の値（電波で 8 発に 1 回）、リプレイ中は無し。
  // 出せなければ false で、note に「--」に添える理由を返す。sAcc はこれを通して出すこと（gnss_acc_unknown は vAcc 用）。
  bool gnss_sacc_shown(float &mps, const char* &note);

  // フォント定義: TFT_eSPI のカスタムフォント（実体は src/flashdata/font_data.h）。
  // ★ マクロなので、使う .cpp が font_data.h を include していること。
  //   display_tft.cpp と display_pages.cpp の両方から使うのでここに置いてある。
  #define AA_FONT_SMALL NotoSansBold15   // 小（地図テキスト等。アンチエイリアス付き）
  #define NM_FONT_MEDIUM Arial_Black22   // 中（ESKF のロール・ピッチ）
  #define NM_FONT_LARGE Arial_Black56    // 大（ヘッダーの速度・真方位）

  extern TFT_eSPI tft;
  // ★ tft.begin()（Core0 の setup_tft()）が PIO を確保し終えたら true。Core1 の setup1() は
  //   これを待ってから setup_sd() する。16bit パラレルの TFT と SD の SDIO はどちらも PIO を使い、
  //   起動直後の同じ数 ms に別々のコアで確保しに行く。TFT_eSPI は「空きを確認 → SM を取る → 載せる」
  //   の間に割り込まれる前提が無く、SM が取れなくても確かめずに進むので、SdFat に先に PIO を
  //   丸ごと取られると画面が死ぬ。順番を決めて競合そのものを無くしてある。
  extern volatile bool tft_pio_ready;
  extern TFT_eSprite backscreen;  // マップ描画用 (240×240px, 16bit)
  extern TFT_eSprite header_footer;  // ヘッダ／フッタ兼用（display_pages.cpp も使う）
  extern TFT_eSprite vsi_sprite;  // VSIインジケーター (VSI_W×240px, 16bit)

  // 詳細画面の見出しのフォント（AA_FONT_SMALL・黒字白背景）を header_footer に入れる。
  // ★ 見出しの前に必ず呼ぶこと。1.04 までは setTextSize(2) だけで、字形は**前の画面が header_footer に
  //   残したフォント**で決まっていた。ふだんは設定画面が残す AA_FONT_SMALL だったが、IAS* の曲線の画面だけ
  //   unloadFont() で抜けていて、その画面と次の画面の最初の 1 フレームが内蔵フォント ×2 の大きな字になった
  //   （MAPLIST や GNSS DETAIL 1 の見出しは 27 文字あり、×2 では 20 文字で切れる）。
  void header_font_detail();
  int draw_average_pitch_label(int x, int y, uint16_t color);  // AA_FONT_SMALL
  constexpr int AVERAGE_ALPHA_LABEL_WIDTH = 12;
  void draw_average_alpha_label(int x, int y, uint16_t color);

#endif

// 緯度経度を TFT スクリーン上のピクセル座標へ変換する。
cord_tft latLonToXY(float lat, float lon, float mapCenterLat, float mapCenterLon, float mapScale, float mapUpDirection);
// Function to calculate the distance between two points (latitude and longitude) using an optimized formula



void draw_gs_track();
void draw_degpersec(double degpersecond);
void draw_link_rssi_value();   // 受信強度の数値。draw_degpersec() の直前に呼ぶ（deg/s より背面）
void draw_map_footer();
void setup_tft();

void draw_header();
void draw_header_tas(int x, TasHdr h, float mps);
void draw_footer();
float get_input_voltage();      // 実測のバッテリー電圧 [V]（ピーク追跡込み）
float get_display_voltage();    // 画面表示用。リプレイ中は CSV の電圧を返す
bool  replay_voltage_active();  // リプレイの電圧を表示中か（USB 判定の抑止に使う）



void toggle_mode();
bool is_trackupmode();
bool is_northupmode();


void draw_compass(float truetrack, uint16_t col);
void draw_nomapdata();   // GNSS の状態の箱（push_backscreen() の最後から呼ぶ。空いている段を探して置く）
// 最後に送った地図に通知の箱（警告・注意・充電ポップアップ・GNSS の状態）が出ていたか。
// 地図を描いていない画面では false。自動減光（backlight.cpp）が見る。
bool map_notice_shown();


//mode draws
void draw_setting_mode(int selectedLine, int cursorLine);
void draw_gnssdetail(int page);
void draw_sddetail(int page);
void draw_replayselect(int page, int cursor);
extern volatile bool loading_replaylist;   // Core1 でリプレイ用ファイル一覧を取得中
extern bool replay_loading_displayed;      // "Stand by..." 表示中（読み込み完了時の再描画判定用）
void draw_variodetail(int page);
void draw_maplist_mode(int maplist_page);
// PC 接続の画面。wipe_code は SD の整理の番号（Re:PONS で打ってもらう 4 桁。-1 = 出さない）、wipe_msg はその知らせ（英字。"" = 無し）。
// 値は .ino が mysd.cpp の sdwipe_screen_get() で読んで渡す（ここでは判断しない）
void draw_pcconnect(int wipe_code = -1, const char* wipe_msg = nullptr);


// IMU / ESKF 画面（ページ1）のメニュー項目。
// display_tft.cpp の描画と GPS_TFT_map.ino の imu_execute() で共有する。
// ページ1: 飛行前の点検手順どおりに「申告 → 較正 → 機能ON」と並べ、その下に
//          姿勢機能の個別スイッチ（自動ロールトリム・風推定）を置く。
//          ★ 操作する項目はぜんぶページ1。2/2 は見るだけ（行は「戻る」と「Exit」だけ）。
#define IMU_MENU_SETPITCH 0
#define IMU_MENU_SETROLL  1
#define IMU_MENU_APPLY    2
#define IMU_MENU_RPYFUNC  3   // Roll/Pitch/Yaw 機能のマスタースイッチ
#define IMU_MENU_AUTOROLL 4   // 直進中のロール自動トリム
#define IMU_MENU_WIND     5   // 風推定
#define IMU_MENU_HEADER   6   // ヘッダー右の大きい枠: 平均ピッチ / 推定 IAS*（docs/pons_tas.md §4.1）
#define IMU_MENU_TASCURVE 7   // 推定 IAS* の案内を 1/2（説明）から開く。押すと 2/2（ピッチ→推定 IAS* の曲線）
#define IMU_MENU_NEXTPAGE 8
#define IMU_MENU_EXIT     9
#define IMU_MENU_COUNT    10

// IMU/ESKF 2/2 — IMU の生値（上）と ESKF の状態（下）。見るだけ。
// Exit はページ1の Exit と同じ（設定を保存して地図画面へ）。
#define IMU2_MENU_BACK     0
#define IMU2_MENU_EXIT     1
#define IMU2_MENU_COUNT    2
#define IMU_PAGE_COUNT     2   // detail_page % IMU_PAGE_COUNT がページ番号
extern int imu2_cursor;   // GPS_TFT_map.ino で定義。ページ2/2のカーソル位置
// 警告音を抑制しているか（充電中 かつ マウント外れ姿勢）。実体は GPS_TFT_map.ino。
// ★ 判断は .ino に置く（CLAUDE.md: display_tft.cpp に判断や発報は置かない）。
bool warn_muted_off_mount();
bool charge_popup_on_screen();   // 充電ポップアップがいま地図に出ているか（短押しで消すのはこれが真のときだけ）
void draw_imudetail(int page);
// IMU / ESKF 画面の入口の案内（全画面の画像。page は 0〜IMU_GUIDE_PAGES-1）。
// 実体は display_pages.cpp、画像は src/flashdata/imu_guide_data.h。
// どの 1 枚を出すかと音声は GPS_TFT_map.ino の imu_guide_start() / imu_guide_next()。
void draw_imu_guide(int page);
// 推定 IAS* の案内（大きい枠を IAS* にしたときに通す 2 画面。docs/pons_tas.md §4.4）。
// page 0 = 説明の画像（src/flashdata/tas_guide_data.h）、1 = 対気速度モデルの曲線（ファームが描く。
// 本体を傾けると点と数字が動く）。どちらを出すかと音声は GPS_TFT_map.ino の tas_guide_*。
void draw_tas_guide(int page);
// IMU / ESKF の状態の色（灰＝IMU 無し / 赤＝要 APPLY / 緑＝準備 OK / 橙＝それ以外）。
// IMU 画面の右上のマークと、設定画面の IMU 行のマークの両方がこれを使う（条件はここだけ。display_tft.cpp）。
uint16_t imu_status_color();
// 状態マーク。色から形を決める（緑・青＝丸 / 赤＝× / グレー＝ハイフン / それ以外＝三角）。r は丸の半径。
// 状態を色で出すところは fillCircle ではなくこれを使う（形でも見分けられるように）。
void draw_status_mark(TFT_eSprite &spr, int cx, int cy, int r, uint16_t col);
// 1bit マスクを指定色で描く（0=透明。display_tft.cpp / display_pages.cpp で共用）。
void draw_mask(TFT_eSprite &spr, int x, int y, int w, int h,
               const uint8_t* data, uint16_t color);

// PONS Link（機体⇄ボート無線）の状態の色（灰＝OFF / 赤＝無応答 / 緑＝正常 / 橙＝未受信・確認中など）。
// WIRELESS LINK 画面の右上のマークと、設定画面の Wireless detail 行のマークの両方がこれを使う。
uint16_t wireless_status_color();
// PONS Link（機体⇄ボート無線）の設定画面。
// 無線方式に依存しない表示にしてある。
void draw_wireless(int cursor);
// 待機中の自動減光の間、地図の中央に DIM MODE と戻し方を出す（低いレイヤー。航跡の直後に呼ぶ）。
void draw_dim_mode_notice();
// 地図以外の画面で減光している間、その画面の上に TFT へ直接 DIM MODE と戻し方を重ねる（GPS_TFT_map.ino の draw_current_screen）。
void draw_dim_mode_notice_tft();
#define WIRELESS_MENU_COUNT 7    // MODE / CH / SF / GROUP / PREFLIGHT / CH SCAN / RETURN
extern int wireless_cursor;
// 選べるチャンネルの雑音の一覧（display_pages.cpp）。WIRELESS 画面の Ch scan から入る。
void draw_chscan();
void push_backscreen();
// 地図画面に ESKF のロール・ピッチを 1 行で描く（リプレイ中を除き常時表示）。
// 背景は敷かず地図の上に直接重ねる。位置は左下の sAcc の 1 行上に固定。
// push_backscreen() の直前に呼ぶこと（バックスクリーンに合成するのでちらつかない）。
void draw_eskf_attitude();
// 自機アイコンのすぐ下に ESKF のヨー角（真方位 3 桁）を描く。
// 黒＝信頼できる（アイコンも機首方向に回っている）、グレー＝信頼できない。
// draw_eskf_attitude() より後に呼ぶこと（TRACKUP では表示位置が近いため）。
void draw_eskf_yaw();
// ESKF の姿勢を画面に出してよいか。リプレイ中は IMU 生データ（.bin）を再生しない
// ＝ 実機（机の上）の姿勢しか無いので、ロール・ピッチ・ヨーはまとめて非表示にする。
bool eskf_display_enabled();
// ESKF のヨーを機首方位として信用してよいか（95%値 < ESKF_YAW_TRUST_95_DEG）。
// リプレイ中は eskf_display_enabled() が false なので常に false になる。
bool eskf_yaw_reliable();
// APPLY（機体ゼロ点の較正）を実行してよい状態か。
// 飛行中に実行すると傾いた姿勢を基準として焼き付けてしまうため、地上に限る。
// デモ・リプレイ中は GNSS が再生データなので、IMU 由来の静止判定で代替する。
bool eskf_calib_allowed();
#ifdef DEBUG_ESKF
// DEBUG_ESKF 有効時のみ、ESKF の詳細（姿勢・ヨーの収束状態）を上部に足す。
// draw_eskf_attitude() の表示位置は変えないこと。
void draw_eskf_debug();
#endif
void draw_vsi();

// ---- ライブ配信の判断の行（LN。live.cpp）に載せる、地図画面の判断 ----
// ★ **描く関数が使っている判断を、同じ関数で集めるだけ**（描かない）。Re:PONS（tools/repons/live_screen.js）は
//   これを描くだけで、判断を計算し直さない（docs/pons_live_stream_plan.md §1.4）。
//   地図画面の描き方に判断を足したら、ここと live.cpp の LN 行と live_screen.js にも足すこと。
#define LIVESCR_ESKF_EN      0x0001   // eskf_display_enabled()
#define LIVESCR_YAW_REL      0x0002   // eskf_yaw_reliable()（機首方位として信用できる。アイコンが機首へ回る）
#define LIVESCR_YAW_HC       0x0004   // eskf_yaw_high_confidence()（偏流の点線）
#define LIVESCR_NEEDS_APPLY  0x0008   // 較正のやり直しが必要（ミラー中は送信機の状態）
#define LIVESCR_GROUND_ROLL  0x0010   // 地上チェックがロールで鳴っている
#define LIVESCR_GROUND_PITCH 0x0020   // 地上チェックがピッチで鳴っている
#define LIVESCR_GST_INVALID  0x0040   // 対地速度・真方位が無効（赤線）
#define LIVESCR_TRACKWARN    0x0080   // 方位変化の警告中（真方位の点滅）。live.cpp が足す
#define LIVESCR_CWARN        0x0100   // コース警告の箱を出す。live.cpp が足す
#define LIVESCR_VSI          0x0200   // VSI を出す（ミラー中は必ず。2026-11-25 まではバリオの音量 > 0）。live.cpp が足す
#define LIVESCR_VARIO_OK     0x0400   // vario_source_ok()（V/S が載っている）
#define LIVESCR_SCANNING     0x0800   // GNSS の状態の箱「Scanning」
#define LIVESCR_WEAK         0x1000   // GNSS の状態の箱「Weak GNSS Signal」
#define LIVESCR_NAV_VALID    0x2000   // get_gnss_fix()（フッターの TC・距離を出す・目的地の線を引く）
#define LIVESCR_WIND         0x4000   // 風の矢印を出す（ヨーが著しく信頼でき、風が載っている）
#define LIVESCR_LEAVING      0x8000   // tas_leaving_ground()（GROUND の札を外した）
struct LiveScreen {
  uint16_t flags;      // LIVESCR_*
  uint8_t  hdr;        // tas_header()（TasHdr）
  uint8_t  strike;     // 大きい枠の横線（0 無し / 1 地上 / 2 向き待ち / 3 GNSS 無し / 4 較正）
  uint8_t  wait;       // tas_ground_wait_sec()
  uint8_t  egs;        // GNSS の速度の状態（0 OK / 1 NO GNSS / 2 YAW ALIGN）
  uint8_t  marker;     // 自機の印（0 測位なしの × / 1 精度の円 / 2 飛行機）
  float    deadband;   // vario_deadband_mps()
};
void live_collect_screen(LiveScreen &s);


void draw_flyinto(double dest_lat, double dest_lon, double center_lat, double center_lon, float scale, float up,int thickness);
void draw_flyinto2(double dest_lat, double dest_lon, double center_lat, double center_lon, float scale, float up,int thickness);
void draw_flyawayfrom(double dest_lat,double dest_lon, double center_lat, double center_lon, float scale, float up);
void draw_track(double center_lat,double center_lon,float scale,float up);
uint16_t mapdata_color(const char* name);  // 地図名の先頭文字 → 描画色
void draw_FlashMaps(double center_lat,double center_lon,float scale,float up);  // 内蔵ポリゴン（SD不要）
void draw_ExtraMaps(double center_lat,double center_lon,float scale,float up);
bool try_draw_km_distance(float scale, float km);
void draw_km_distances(float scale);
void draw_boot_title();   // 起動直後のタイトル（白画面を埋めるため setup() からも呼ぶ）
void format_compile_stamp(char *buf, size_t n); // __DATE__/__TIME__ から起動画面用の "YYYYMMDD hh:mm" を作る（GPS_TFT_map.ino）
// 起動時センサーチェックの進捗表示（draw_boot_progress() 用）。まだ確認できていない項目は PENDING。
enum BootCheckState : uint8_t { BOOT_CHECK_PENDING, BOOT_CHECK_OK, BOOT_CHECK_NG };
// setup() の間、センサーの初期化が終わった順に OK/NG を出す。
// draw_boot_diag(0) が最終結果（SD含む）を出すまでの「INITIALIZING SENSORS ...」が
// 何も変わらず 1 秒近く固まって見える体感時間を減らすための中間表示。
void draw_boot_progress(BootCheckState imu, BootCheckState airdata, BootCheckState gnss);
void startup_demo_tft();
// 過放電（3.0V 未満）ラッチの全画面警告／完全ロック描画と、SD 裏コマンド解除完了通知。
// usb_locked=true（USB 接続中）は完全ロック表示、false（電池単体）はボタン進行案内を出す。
void draw_overdischarge_warning_screen(bool usb_locked, bool can_dismiss);
// via_serial = Re:PONS（PONS:BATT_UNLOCK）で解除した。false は SD の batt_unlock.txt（2026-12-01〜）
void draw_overdischarge_cleared_screen(bool via_serial = false);
void draw_demo_biwako();
void draw_replay_indicator();
// 線分を backscreen の矩形にクリップする。完全に画面外なら false を返す。
// TFT_eSPI の drawWedgeLine / drawLine は画面外の端点をそのまま走査するため、
// 高倍率で端点が数千px 外に出ると 1 フレームに数百ms かかる。描画前に必ず通すこと。
bool clip_line_to_screen(int* x0, int* y0, int* x1, int* y1);
// 地図座標から作った線を描く（クリップ済み・非アンチエイリアスの太線）。
// 道路やトラックのように本数が多い描画に使う。drawWideLine は画素ごとに
// readPixel を呼ぶため本数が多いと極端に遅い（実装のコメント参照）。
void draw_map_line(int x0, int y0, int x1, int y1, int w, uint16_t col);
void draw_map(float mapUpDirection, double center_lat, double center_lon,float mapScale, const mapdata* mp,uint16_t color);
// 複数リングをまとめて even-odd 規則で塗りつぶす（島＝穴が自動的に抜ける）。
// ring_start は要素数 nrings+1 で、リング i の点は [ring_start[i], ring_start[i+1])。
// 辺数が上限を超える場合は何も描かず false を返す。
bool fill_polygon_evenodd(const int16_t* xs, const int16_t* ys,
                          const uint16_t* ring_start, uint8_t nrings, uint16_t color);
void draw_nofix_cross();                              // GNSS fix なし時のグレー × 描画
void draw_hacc_circle(double scale, uint32_t hacc_mm); // hAcc 不良・gnssFixOK=false 時の不確かさ円描画
void draw_triangle(int ttrack,float steer_angle);   // steer_angle は小数のまま渡す（しきい値 15/55/100 度を正確に判定するため）
void draw_course_warning(float steer_angle);   // 左右の判定だけに使う。int だと |ズレ|<1度 で左右が逆になる
void draw_pilon_takeshima_line(double mapcenter_lat, double mapcenter_lon,float scale, float upward);
void draw_pilon_takeshima_marks(double mapcenter_lat, double mapcenter_lon,float scale, float upward);

#endif  // DISPLAY_TFT_H


