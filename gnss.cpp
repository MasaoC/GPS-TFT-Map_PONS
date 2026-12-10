// ============================================================
// File    : gnss.cpp
// Project : PONS v7 (Pilot Oriented Navigation System for HPA)
// Role    : GNSS受信・解析の実装（u-blox UBX バイナリ受信）。
//           UBX NAV-PVT/NAV-SAT の解析、衛星情報収集、
//           位置・速度・時刻の取得、リプレイ管理、
//           地点選択式のデモ飛行（琵琶湖/白浜/笠岡/富士川/東京湾）、
//           フライトログCSVへの定期保存トリガー、
//           AssistNow Autonomous（衛星軌道の自己予測）の設定と状況の記録。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/11/07
// ============================================================
// 対象は u-blox SAM-M10Q 固定。Quectel LC86G 対応は v0.947 で削除済み（settings.h 参照）。
#include <Arduino.h>

#include "gnss.h"
#include "link.h"   // ミラー表示（受信モード）
#include "mysd.h"
#include "src/navdata.h"
#include "settings.h"
#include "display_tft.h"
#include "airdata.h"
#include "imu.h"
#include "src/imulog.h"   // 姿勢 ESKF のオフライン開発用 生データロガー
#include "attitude.h" // 姿勢 ESKF（機上リアルタイム版）
#include "power.h"    // power_sw_off_on_usb()（電池電圧が読めないときは CSV を空欄に）
#include "gnss_dbd.h" // 航法データベースを SD に置いて、BT1 が切れていた起動で戻す（受けた UBX を渡す・TTFF の行の添え書き）

// GPS_TFT_map.ino で定義されている USERLED 永続点灯フラグ（致命エラー時に true にする）
extern volatile bool userled_forced_on;

// GNSS時刻を最後に受信したときのmillis()（Euler角ログの時刻推定用）
static uint32_t gnss_fix_millis = 0;
uint32_t get_gnss_fix_millis() { return gnss_fix_millis; }

// v6 は u-blox SAM-M10Q 専用。Mediatek(PMTK) / Quectel(PAIR) 用のコマンド定義は
// v5 以前のモジュール向けだったため削除した（必要になったら git 履歴から戻す）。


// --- u-blox UBX バイナリ NAV メッセージ設定 ---
// チェックサムは Fletcher-8（class〜payloadの全バイトに対して計算）
//
// UBX-CFG-PRT: UART1 を 38400bps・UBX プロトコルのみ（NMEA 無効）に設定
//   inProtoMask=0x0001(UBX only), outProtoMask=0x0001(UBX only)
#define UBLOX_CFG_PRT_38400_UBXONLY {0xB5,0x62,0x06,0x00,0x14,0x00,0x01,0x00,0x00,0x00,0xC0,0x08,0x00,0x00,0x00,0x96,0x00,0x00,0x01,0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x7B,0x54}
// UBX-CFG-MSG: NAV-PVT(01 07) rate=1（毎測位で送信 → GNSS_NAV_RATE_HZ）
#define UBLOX_ENABLE_NAVPVT  {0xB5,0x62,0x06,0x01,0x03,0x00,0x01,0x07,0x01,0x13,0x51}
// ★ NAV-SAT / NAV-DOP / NAV-AOPSTATUS の rate は「何回の測位に 1 回」。測位のレート（settings.h の GNSS_NAV_RATE_HZ）から作る
//   （2026-11-15〜。それまでは 2Hz 前提の固定のバイト列で、rate=2 が 1Hz・rate=20 が 0.1Hz だった）。
//   送るのは ubx_cfg_msg_rate()（下）。チェックサムは ubx_send_packet が付ける。
static_assert(GNSS_NAV_RATE_HZ == 2 || GNSS_NAV_RATE_HZ == 4, "GNSS_NAV_RATE_HZ は 2 か 4");
static_assert(GNSS_APP_RATE_HZ >= 1 && GNSS_NAV_RATE_HZ % GNSS_APP_RATE_HZ == 0, "GNSS_APP_RATE_HZ は GNSS_NAV_RATE_HZ を割り切る値");
#define GNSS_EPOCHS_1HZ    ((uint8_t)(GNSS_NAV_RATE_HZ))        // 1Hz（星座画面の NAV-SAT・NAV-DOP・NAV-AOPSTATUS）
#define GNSS_EPOCHS_01HZ   ((uint8_t)(GNSS_NAV_RATE_HZ * 10))   // 0.1Hz（ナビ画面の NAV-SAT）
// UBX-CFG-NAV5: ダイナミックモデルを Airborne <1g（dynModel=6）に設定
//   mask=0x0001（dynModel のみ変更）、payload 36 bytes
#define UBLOX_CFG_NAV5_AIRBORNE1G \
  {0xB5,0x62,0x06,0x24,0x24,0x00, \
   0x01,0x00,0x06,0x00, \
   0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00, \
   0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00, \
   0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00, \
   0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00, \
   0x55,0xB4}
// UBX-CFG-VALSET: CFG-ANA-USE_ANA（0x10230001）= 1 / 0。AssistNow Autonomous の有効・無効。
//   layers=0x03（RAM と BBR）。**BBR にも書くのは、電源投入の瞬間から有効にしておくため。**
//   BBR は BT1 で保たれるので、こちらが設定を送る前（起動直後の約 1 秒）の測位から
//   保存済みの予測軌道が使われる。旧形式の CFG-NAVX5 ではなく、u-blox が M10 で推奨する
//   VALSET で送る（Interface description UBX-21035062 §4.9.1）。
#define UBLOX_CFG_ANA_ON  {0xB5,0x62,0x06,0x8A,0x09,0x00,0x00,0x03,0x00,0x00,0x01,0x00,0x23,0x10,0x01,0xD1,0xD0}
#define UBLOX_CFG_ANA_OFF {0xB5,0x62,0x06,0x8A,0x09,0x00,0x00,0x03,0x00,0x00,0x01,0x00,0x23,0x10,0x00,0xD0,0xCF}
// UBX-CFG-VALSET: CFG-MSGOUT-UBX_NAV_AOPSTATUS_UART1（0x2091007A）= GNSS_EPOCHS_1HZ（その回数の測位に 1 回 = 1Hz）。
//   layers=0x01（RAM のみ。毎回の起動で送り直すので BBR に残す必要は無い）。
//   「ON になったか」を GNSS 自身の申告で確かめるのと、計算中の時間を測るのに使う。
//   payload（チェックサムは ubx_send_packet が付ける）
#define UBLOX_AOPSTATUS_1HZ_PAYLOAD {0x00,0x01,0x00,0x00,0x7A,0x00,0x91,0x20,GNSS_EPOCHS_1HZ}

// --- GNSS 最新値の保持変数 ---
// UBX NAV-PVT（リプレイ中は CSV）から取り出した値をここに保存し、getter 経由で公開する。
double stored_longitude, stored_latitude, stored_truetrack, stored_gnss_altitude, stored_fixtype, stored_gs;
int stored_numsats;

// --- 最大 G/S 保持変数 ---
// all          : 起動後の全時間最大 G/S [m/s]
// m5           : 直近 5 分間の最大 G/S [m/s]（5分間更新がなければ現在値にリセット）
// *_hour / *_min : 最大値を記録した時刻（JST 時・分）
// ★ **自機の分と、受信した送信機の分を別々に持つ**（2026-11-23〜、ユーザー）。表示はいま画面に出している方
//   （ミラー中は送信機、それ以外は自機。maxgs_shown()）。以前は 1 組で、受信できている間だけ送信機の速度を入れ、
//   切れている（NO SIGNAL）間は自機の速度を入れていたので、電波が入ったり切れたりする所では**ボートの最高速が
//   機体の MAX G/S に混ざって**、受信が戻ったあとも残っていた。それぞれ自分の供給元だけで更新する。
struct MaxGs {
  float all;  int all_hour;  int all_min;
  float m5;   int m5_hour;   int m5_min;
  unsigned long m5_last_update;  // 5分保持の最終更新時刻 [ms]
  float prev_gs;                 // 直前のエポックの速度（feed_maxgs）。-1 = 直前は使えなかった
};
static MaxGs maxgs_own  = {0, 0, 0, 0, 0, 0, 0, -1.0f};   // 自機の GNSS（デモ・リプレイの速度もこちら）
static MaxGs maxgs_link = {0, 0, 0, 0, 0, 0, 0, -1.0f};   // 受信した送信機のフレーム
bool gnss_connection = false;  // GNSS モジュールから1文字でも受信したことがあるか
// ★ 最後にバイトが届いた時刻。**飛行中の断線を検出するために要る。**
//   gnss_connection だけだと一度 true になったら戻らないので、コネクタが抜けても
//   画面は正常なまま航法を続けてしまっていた（get_gnss_connection 参照）。
static uint32_t gnss_last_byte_ms = 0;
// 設定コマンド（gnss_setup_impl の send_config）が全部 ACK されたか（起動画面の進捗表示用）。
// GNSS が設定を失って送り直したとき（gnss_ubx_watchdog）は、その結果で上書きする。
static bool gnss_cfg_ok = false;
// デモ飛行の現在地点（DEMO_OFF でデモ停止）。GNSS を使わず仮想位置を生成する。
demo_site_t demo_site = DEMO_OFF;
double demo_lat = PLA_LAT;        // 仮想機体の現在位置
double demo_lon = PLA_LON;
double demo_mps = 0;              // 仮想対地速度 [m/s]
double demo_truetrack = 280;      // 仮想真方位 [deg]

// --- 衛星情報・受信フレームログ ---
SatelliteData satellites[MAX_SATELLITES];  // 最大 MAX_SATELLITES 衛星分のデータを保持（PRN 0 = 空き）
char last_nmea[MAX_LAST_NMEA][NMEA_MAX_CHAR];   // 直近の受信フレーム概要のリングバッファ（GNSS詳細画面用）
unsigned long last_nmea_time[MAX_LAST_NMEA];     // 各フレームの受信時刻（受信途絶の監視にも使う）
// 受けた UBX フレームの数。GNSS へ設定を送り直したあと、本当に UBX が戻ったかを見る（gnss_ubx_watchdog）。
// ★ last_nmea_time[] は gnss_setup() の終わりで「今」に揃えるので、戻ったかの判定には使えない。
static uint32_t ubx_frames = 0;
// 受信がうまくいっているかの数（航法データベースの "GNSS DBD IO" の行が、吸い出し・戻しの前後の差を出す）。
//   ubx_ck_errors  : チェックサムが合わなかった UBX フレーム（バイトが欠けた・化けた）
//   gnss_rx_ovf    : 受信 FIFO（GNSS_SERIAL_FIFO_SIZE）があふれた回数
//   s_rx_backlog_peak : gnss_loop() に入った時点で FIFO にたまっていたバイト数の最大（取ると 0 に戻る）
static uint32_t ubx_ck_errors = 0;
static uint32_t gnss_rx_ovf = 0;
static int      s_rx_backlog_peak = 0;
uint32_t gnss_ubx_ck_errors() { return ubx_ck_errors; }
uint32_t gnss_rx_overflows()  { return gnss_rx_ovf; }
int gnss_rx_backlog_peak_take() { const int v = s_rx_backlog_peak; s_rx_backlog_peak = 0; return v; }
unsigned long last_gnss_setup_time = 0;   // 最後に gnss_setup() を呼んだ時刻（再接続ガード用）
int stored_nmea_index = 0;               // リングバッファの書き込み位置
bool new_location_arrived = false;       // 新しい位置情報が届いたことを Core0 に知らせるフラグ
bool newcourse_arrived = false;          // 新しいコース情報が届いたフラグ（毎秒更新）

// --- 測位品質（DOP・フィックスタイプ・使用衛星 PRN） ---
// UBX NAV-PVT / NAV-DOP / NAV-SAT の受信時に更新する。
#define GSA_MAX_PRN 12
static int    gsa_fixtype = 1;                // 1=No Fix, 2=2D, 3=3D
static float  gsa_pdop    = 0.0f;             // Position DOP
static float  gsa_hdop    = 0.0f;             // Horizontal DOP
static float  gsa_vdop    = 0.0f;             // Vertical DOP
static int    gsa_prns[GSA_MAX_PRN] = {};     // 測位に使用中の衛星 PRN（0=未使用）
static int    gsa_numsat  = 0;                // 測位使用衛星数

// --- AssistNow Autonomous（衛星軌道の自己予測）の状態 ---
// 仕組みと条件は README の「GNSS の起動を速くする」。ここは GNSS DETAIL 3 と log.txt 用。
static int8_t   ana_state      = -1;     // NAV-AOPSTATUS の useAOP（-1=まだ届いていない）
static bool     ana_busy       = false;  // 予測を計算中か（NAV-AOPSTATUS status≠0）
static uint32_t ana_busy_ms    = 0;      // 計算していた時間の累計（ログを書くたびに 0 へ）
static uint32_t ana_last_ms    = 0;      // 前回 NAV-AOPSTATUS を受けた millis()
static uint8_t  ana_data_svs   = 0;      // 予測データを持っている衛星数（NAV-SAT aopAvail）
static uint8_t  ana_orbit_svs  = 0;      // いま予測軌道を使っている衛星数（NAV-SAT orbitSource=4）
static uint8_t  eph_orbit_svs  = 0;      // いま放送暦を使っている衛星数（NAV-SAT orbitSource=1）
// 起動後最初の fix のあと、次の NAV-SAT で「どの軌道で測ったか」を 1 行残すための印。
// fix の瞬間ではなく次の NAV-SAT にするのは、NAV-SAT が 10 秒に 1 回なので、
// fix の瞬間に手元にある値は**まだ 1 度も届いていない（0 のまま）**ことがあるため。
static bool     ana_fix_report_pending = false;

// この起動で ANA をどうしたか（2026-11-13〜。settings.h の GNSS_ANA_OFF_ON_COLD が 1 なら、BT1 が切れていた起動＝コールドスタートのときだけ切る。
// 2026-11-14 から既定は 0 で、コールドの起動でも有効のまま）。
// SPG 5.10 は「コールドスタートのあと、ANA が有効だと QZSS を航法に使わない」（SPG 5.30 のリリースノート
// UBXDOC-304424225-20393 §5 の "SPG 5.10 limitation"。回避策は ANA を無効にすること）。
// 起動時は BT1 の生死が最初の NAV-PVT まで分からないので、そのあと gnss_ana_boot_tick() が送る。
// ANA_MODE_OFF_TEST は机の上のコールドスタートの試験（PONS:DBD,COLD / COLDONLY）で切ったとき（2026-11-14〜。gnss_ana_off_for_cold_test()）。
enum { ANA_MODE_UNDECIDED = 0, ANA_MODE_ON, ANA_MODE_OFF_COLD, ANA_MODE_OFF_SETTING, ANA_MODE_OFF_TEST };
static uint8_t  s_ana_mode        = ANA_MODE_UNDECIDED;
static uint32_t s_ana_ack_wait_ms = 0;   // gnss_ana_boot_tick() が送って返事を待っている間、送った millis()（0=待っていない）
static const char* ana_mode_str() {
  switch (s_ana_mode) {
    case ANA_MODE_ON:          return "on";
    case ANA_MODE_OFF_COLD:    return "off(cold)";
    case ANA_MODE_OFF_SETTING: return "off(setting)";
    case ANA_MODE_OFF_TEST:    return "off(test)";
    default:                   return "?";
  }
}

// UBX ハンドラーから参照するため前方宣言
void removeStaleSatellites();

// ============================================================
// UBX バイナリ受信パーサー（実 GNSS 受信用）
// リプレイモードはこの経路を通らず、SD の飛行 CSV から直接値を設定する。
// ============================================================
// NAV-SAT の最大ペイロード（55 SVs×12+8=668）と、NAV-ORB（データベースの全衛星。最大 255×6+8=1538。
// gnss_dbd.cpp が戻した直後にポールする）を収める。
#define UBX_PAYLOAD_BUF_SIZE 1600

// UBX パーサー ステートマシン状態
enum UbxParseState {
  UBX_SYNC1=0, UBX_SYNC2, UBX_CLASS_ST, UBX_ID_ST,
  UBX_LEN1_ST, UBX_LEN2_ST, UBX_PAYLOAD_ST, UBX_CKA_ST, UBX_CKB_ST
};
static UbxParseState ubx_state   = UBX_SYNC1;
static uint8_t  ubx_cls          = 0;   // 受信中フレームのクラス
static uint8_t  ubx_msgid        = 0;   // 受信中フレームの ID
static uint16_t ubx_paylen       = 0;   // ペイロード長（バイト）
static uint16_t ubx_payidx       = 0;   // ペイロード書き込み位置
static uint8_t  ubx_cka_acc      = 0;   // チェックサム計算用 CK_A 累積
static uint8_t  ubx_ckb_acc      = 0;   // チェックサム計算用 CK_B 累積
static uint8_t  ubx_rx_cka       = 0;   // 受信 CK_A 一時保存
static uint8_t  ubx_buf[UBX_PAYLOAD_BUF_SIZE];  // ペイロード受信バッファ

// UBX NAV-PVT から得た GNSS データ（get_gnss_date/get_gnss_time・ログ保存などで参照）
static bool     ubx_time_valid   = false;  // UTC 時刻フィールドが有効か
static bool     ubx_date_valid   = false;  // UTC 日付フィールドが有効か
static uint16_t ubx_year         = 0;
static uint8_t  ubx_month        = 0;
static uint8_t  ubx_day          = 0;
static uint8_t  ubx_hour         = 0;
static uint8_t  ubx_min          = 0;
static uint8_t  ubx_sec          = 0;
static uint8_t  ubx_cs           = 0;    // センチ秒（nano フィールドから変換）
static bool     ubx_pos_valid    = false; // 有効な 2D/3D フィックスがあるか
static bool     ubx_pvt_valid    = false; // NAV-PVT を1回以上受信したか
static bool     ubx_pvt_updated  = false; // 新しい NAV-PVT が届いたことを gnss_loop() に通知
static bool     ubx_sat_updated  = false; // 新しい NAV-SAT が届いた
static uint32_t ubx_hacc_mm      = 0;     // 水平精度推定値（NAV-PVT bytes 40-43、mm 単位）
static uint32_t ubx_vacc_mm      = 0;     // 垂直精度推定値（NAV-PVT bytes 44-47、mm 単位）
static uint32_t ubx_sacc_mmps    = 0;     // 速度精度推定値（NAV-PVT bytes 68-71、mm/s 単位）
static float    ubx_veld_mps     = 0.0f;  // 垂直速度（NAV-PVT velD bytes 56-59、上昇正、m/s）
// NED 水平速度。姿勢 ESKF の速度観測に使う（旋回中の遠心加速度を分離して真の重力方向を得るため）。
// 符号は UBX の定義どおり N/E 正のまま保持する（velD だけは従来仕様に合わせて上昇正へ反転済み）。
static float    ubx_veln_mps     = 0.0f;  // 北向き速度（NAV-PVT velN bytes 48-51、m/s）
static float    ubx_vele_mps     = 0.0f;  // 東向き速度（NAV-PVT velE bytes 52-55、m/s）
static uint32_t ubx_itow_ms      = 0;     // GPS 週内時刻（NAV-PVT iTOW bytes 0-3、ms）
static bool     ubx_gnssFixOK    = false; // NAV-PVT flags bit0: gnssFixOK（GNSS フィックスが有効かつ品質 OK）
// 時刻の精度の見積もり（NAV-PVT tAcc bytes 12-15、ns）。fix の前でも、GNSS の時計（RTC。BT1 が生きているとき）から
// 時刻が出ていればその確からしさが入る。GNSS の時刻の助け合い（link_assist.cpp）が、時刻を仲間へ渡すときに添える（2026-11-13〜）
static uint32_t ubx_tacc_ns      = 0xFFFFFFFFUL;
static bool     s_rtc_alive_on_boot = false; // 起動直後に GNSS 内部 RTC が生きていたか（MS621FE 生存判定）
static bool     s_rtc_boot_checked  = false;

bool gnss_rtc_alive_on_boot() { return s_rtc_alive_on_boot; }
bool gnss_rtc_boot_checked()  { return s_rtc_boot_checked; }

// UBX-NAV-PVT (class=0x01, id=0x07, payload=92 bytes) ハンドラー
// 位置・速度・時刻・衛星数・フィックスタイプをすべて解析して内部変数を更新する。
// ---- 自分の GNSS の時刻の飛びと、時刻を仲間へ渡してよいか（2026-11-14〜。gnss.h の gnss_own_time_trusted()）----
// ★ 11/14、v7 の受信機（主基板 F）が LoRa で正しい時刻をもらったあと、fix しないまま 4〜15 分たって GNSS の時刻が
//   約 +17 分飛んだ（2 回）。画面の時刻・log.txt がそのまま飛び、その時刻を仲間へ渡すおそれもあった。
//   GNSS の中で何が起きたかはまだ分からないので、飛んだ前後の NAV-PVT の中身（valid・flags2・tAcc・fix・衛星数）を残す。
// 前の NAV-PVT の時刻に本体の時計（millis）の経過を足した「あるべき時刻」と比べる。リプレイの間は NAV-PVT を読み捨てるので
// ここも呼ばれない（ubx_* は CSV の値になるが、こちらは自分の変数で覚えているので、抜けたあとも比べられる）。
static bool     s_tw_have       = false;   // 比べる元がある
static int64_t  s_tw_utc_ms     = 0;       // 前の NAV-PVT の UTC [ms]（1970 年から）
static uint32_t s_tw_ms         = 0;       // それを受けた millis()
static uint8_t  s_tw_logs       = 0;
static bool     s_tw_init       = false;
static bool     s_time_trusted  = false;
bool gnss_own_time_trusted() { return s_time_trusted; }

static int64_t tw_days_from_civil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

static void own_time_watch(const uint8_t *p, uint8_t fixType, bool fixOK, uint8_t numSV) {
  if (!s_tw_init) {   // 最初の NAV-PVT（s_rtc_alive_on_boot はこの前に決まっている）
    s_tw_init = true;
    if (s_rtc_alive_on_boot) s_time_trusted = true;
  }
  if (fixOK) s_time_trusted = true;
  if (!ubx_date_valid || !ubx_time_valid) {
    // 時刻が消えた（GNSS のリセット・コールドスタートの試験）。次の時刻は確かめ直すまで渡さない。
    // 比べる元は残す（戻ってきた時刻が飛んでいれば残す）
    if (s_tw_have && !fixOK) s_time_trusted = false;
    return;
  }
  const uint32_t now  = gnss_fix_millis;   // この NAV-PVT を受けた時刻（handle_navpvt が入れた直後）
  const int32_t  nano = (int32_t)((uint32_t)p[16] | ((uint32_t)p[17] << 8) | ((uint32_t)p[18] << 16) | ((uint32_t)p[19] << 24));
  const int64_t  utc  = (tw_days_from_civil(ubx_year, ubx_month, ubx_day) * 86400LL
                         + ubx_hour * 3600LL + ubx_min * 60LL + ubx_sec) * 1000LL + nano / 1000000;
  if (s_tw_have) {
    const int64_t expect = s_tw_utc_ms + (int64_t)(uint32_t)(now - s_tw_ms);
    const int64_t diff   = utc - expect;
    if (diff > GNSS_TIME_JUMP_MS || diff < -GNSS_TIME_JUMP_MS) {
      if (!fixOK) s_time_trusted = false;
      if (s_tw_logs < GNSS_TIME_JUMP_LOG_MAX) {
        s_tw_logs++;
        const uint32_t e = (uint32_t)(((expect % 86400000LL) + 86400000LL) % 86400000LL) / 1000UL;   // あるべき時刻の時分秒
        enqueueTask(createLogSdfTask(
            "GNSS TIME JUMP: %+.1fs expected %02lu:%02lu:%02luZ got %04u-%02u-%02u %02u:%02u:%02u.%02uZ "
            "(valid=0x%02X flags2=0x%02X tAcc=%.3fs fixType=%u fixOK=%u sv=%u share=%s)",
            (float)diff / 1000.0f, (unsigned long)(e / 3600UL), (unsigned long)(e / 60UL % 60UL), (unsigned long)(e % 60UL),
            (unsigned)ubx_year, (unsigned)ubx_month, (unsigned)ubx_day, (unsigned)ubx_hour, (unsigned)ubx_min,
            (unsigned)ubx_sec, (unsigned)ubx_cs, (unsigned)p[11], (unsigned)p[22],
            ubx_tacc_ns == 0xFFFFFFFFUL ? -1.0f : ubx_tacc_ns / 1e9f, (unsigned)fixType, (unsigned)fixOK,
            (unsigned)numSV, s_time_trusted ? "yes" : "no"));
      }
    }
  }
  s_tw_have   = true;
  s_tw_utc_ms = utc;
  s_tw_ms     = now;
}

// ---- 測位の瞬間から、この NAV-PVT を処理するまでの時間 [µs]（姿勢 ESKF の GNSS 速度の遅れの補償用。2026-11-15〜）----
// 「処理した時刻 − iTOW」は、Core0 が描画などで受け取りに行けなかったぶん数十〜数百 ms 揺れる。その最小値
// （＝待たされなかったときの値）を 15 秒の箱 2 つ（いまの箱と 1 つ前の箱）で持ち、いまの値との差を「待たされた時間」とする。
// 本体の時計のずれ（数十 ppm）は 30 秒で数 ms 以内。最小値から 10 秒以上離れたら（iTOW の週またぎ・時刻の飛び・
// GNSS のリセット）数え直す。これに settings.h の ESKF_GNSS_VEL_DELAY_MS（待たされなくてもかかる遅れ）を足して返す。
// ESKF_GNSS_VEL_DELAY_MS が負なら 0（補償しない）。tools/imulog/eskf.py の itow_host_time_causal() と同じ。
static uint32_t navpvt_age_us(uint32_t itow_ms) {
#if ESKF_GNSS_VEL_DELAY_MS < 0
  (void)itow_ms;
  return 0;
#else
  static bool     have_cur = false, have_prev = false, have_b0 = false;
  static int32_t  cur = 0, prev = 0;
  static uint32_t b0_ms = 0;
  const uint32_t now_ms = (uint32_t)(time_us_64() / 1000ULL);
  const int32_t  off    = (int32_t)(now_ms - itow_ms);
  if (have_cur || have_prev) {
    const int32_t ref = !have_prev ? cur : (!have_cur ? prev : (cur < prev ? cur : prev));
    const int32_t d   = off - ref;
    if (d > 10000 || d < -10000) { have_cur = have_prev = have_b0 = false; }
  }
  if (!have_b0) { have_b0 = true; b0_ms = now_ms; }
  else if ((uint32_t)(now_ms - b0_ms) >= 15000UL) { prev = cur; have_prev = have_cur; have_cur = false; b0_ms = now_ms; }
  if (!have_cur || off < cur) { cur = off; have_cur = true; }
  const int32_t mn     = (have_prev && prev < cur) ? prev : cur;
  const uint32_t wait  = (uint32_t)(off - mn);                 // 待たされた時間 [ms]（0 以上）
  const uint32_t age   = (wait + (uint32_t)ESKF_GNSS_VEL_DELAY_MS) * 1000UL;
  return age ? age : 1;    // 0 は「補償しない」の意味なので避ける（①だけ補償・待たされなかった回）
#endif
}

// ---- 4Hz の測位のうち、位置・時刻・画面・CSV・無線などへ通すのは GNSS_APP_RATE_HZ（2Hz）ぶんだけ（2026-11-15〜）----
// iTOW を 500ms の区切りに分け、区切りごとに最初の 1 回だけ通す。4Hz（iTOW = 0, 250, 500, 750 …）なら 0 と 500 が通り、
// 2026-11-14 までの 2Hz と同じ時刻の測位が同じ間隔で流れる。GNSS が 2Hz のまま（4Hz を断った・設定前）なら全部通る。
// iTOW が進まない・おかしいときの保険に、1 秒通していなければ通す。
static bool navpvt_app_epoch(uint32_t itow_ms) {
  static bool     have = false;
  static uint32_t last_bucket = 0, last_ms = 0;
  const uint32_t bucket = itow_ms / (1000UL / GNSS_APP_RATE_HZ);
  const uint32_t now = millis();
  if (have && bucket == last_bucket && (uint32_t)(now - last_ms) < 1000UL) return false;
  have = true; last_bucket = bucket; last_ms = now;
  return true;
}

static void handle_navpvt(const uint8_t *p, uint16_t len) {
  if (len < 84) return;

  // ---- 姿勢 ESKF と生 IMU ログ: 全部の測位（GNSS_NAV_RATE_HZ）で ----
  // ★ ここでは ubx_* / stored_* に触らない（下の「2Hz ぶんだけ」の測位でしか変えない）。使うのはこのパケットの値だけ。
  {
    const uint32_t itow = (uint32_t)(p[0]|(p[1]<<8)|(p[2]<<16)|((uint32_t)p[3]<<24));
    const int32_t  vN   = (int32_t)(p[48]|(p[49]<<8)|(p[50]<<16)|(p[51]<<24));
    const int32_t  vE   = (int32_t)(p[52]|(p[53]<<8)|(p[54]<<16)|(p[55]<<24));
    const int32_t  vD   = (int32_t)(p[56]|(p[57]<<8)|(p[58]<<16)|(p[59]<<24));
    const uint32_t sAcc = (uint32_t)(p[68]|(p[69]<<8)|(p[70]<<16)|((uint32_t)p[71]<<24));
    const uint32_t age  = navpvt_age_us(itow);   // 全部の NAV-PVT で呼ぶ（最小値を追うため）
    // 姿勢 ESKF のオフライン開発用に、GNSS 速度を生 IMU ログへ同じ時間軸で記録する。
    // velD は UBX 原義（下降正）のまま記録し、PC 側で NED をそのまま扱えるようにする。
    imulog_push(IMULOG_ID_GNSSVEL, itow, IMULOG_ACC_NONE,
                vN * 1e-3f, vE * 1e-3f, vD * 1e-3f, sAcc * 1e-3f);
    // 姿勢 ESKF の速度観測。3D フィックス時のみ渡す（品質の最終判断は sAcc で ESKF 側が行う）。
    // リプレイ中は CSV 由来の値なので渡さない。
    if ((p[21] & 0x01) != 0 && p[20] >= 3 && !getReplayMode()) {
#if ESKF_GNSS_VEL_DELAY_MS >= 0
      // ★ 遅れを補償するときは、先に溜まっている IMU のサンプルを推定へ渡して、推定を「いま」まで進めておく。
      //   gnss_loop() は loop() の頭で、imu_update() より前に走る。直前の描画（85〜128ms）の間のサンプルがまだ渡っておらず、
      //   推定はそのぶん古い。古いままだと「測位の瞬間」が速度の履歴より新しくなって、補償が効かない回が出る
      //   （tools/imulog/eskf.py は測位が届いた時点まで伝播してから観測を入れるので、こうしないと機上と合わない）。
      //   補償しない（負）ときは 2026-11-14 までと同じ動きのままにするため、呼ばない。
      imu_service_if_due();
#endif
      attitude_on_gnss_velocity(vN * 1e-3f, vE * 1e-3f, vD * 1e-3f, sAcc * 1e-3f, age);
    }
    if (!navpvt_app_epoch(itow)) return;
  }

  // UTC 日時フィールド（valid bits: bit0=validDate, bit1=validTime）
  uint8_t valid  = p[11];
  ubx_date_valid = (valid & 0x01) != 0;
  ubx_time_valid = (valid & 0x02) != 0;
  ubx_tacc_ns    = (uint32_t)p[12] | ((uint32_t)p[13] << 8) | ((uint32_t)p[14] << 16) | ((uint32_t)p[15] << 24);
  if (ubx_date_valid) {
    ubx_year  = (uint16_t)(p[4] | (p[5] << 8));
    ubx_month = p[6];
    ubx_day   = p[7];
    // u-blox は起動直後に validDate=1 でも year=2000/month=0/day=0 を返すことがある。
    // 2020 年以前・月日ゼロは未取得と同じく無効とみなす。
    // 月・日は上限も確認する。月は GPS_TFT_map.ino の days_in_month[] の添字に使われるため、
    // 13 以上が通ると配列外読み出しになる（utcToJst() は既に両側チェックしている）。
    if (ubx_year < 2020 || ubx_month == 0 || ubx_month > 12 || ubx_day == 0 || ubx_day > 31) {
      ubx_date_valid = false;
    }
  }

  // 起動後最初の NAV-PVT で、衛星測位前（未補足）でも有効な日時が届いたかを記録する。
  // 有効であればバックアップ電池（MS621FE）が生きて RTC を保持していた証拠。
  if (!s_rtc_boot_checked) {
    s_rtc_boot_checked = true;
    if (ubx_date_valid && ubx_year >= 2026) {
      s_rtc_alive_on_boot = true;
    }
  }
  // 時刻も範囲を確かめる（日付と同じ考え方。sec は閏秒の 60 まで）。範囲外は「時刻なし」として扱う
  if (ubx_time_valid && (p[8] > 23 || p[9] > 59 || p[10] > 60)) ubx_time_valid = false;
  if (ubx_time_valid) {
    ubx_hour  = p[8];
    ubx_min   = p[9];
    ubx_sec   = p[10];
  }
  // nano (int32, ナノ秒) → センチ秒に変換
  // ★ uint32_t に揃えてから組む（int へ昇格した p[19] << 24 は符号ビットへ溢れうる）。
  //   nano が負（秒の手前に丸めた）なら 0 にしている。測位は 0.5 秒刻みにそろうので、負になっても数 µs で、丸めの直しは要らない
  int32_t nano = (int32_t)((uint32_t)p[16] | ((uint32_t)p[17] << 8) | ((uint32_t)p[18] << 16) | ((uint32_t)p[19] << 24));
  ubx_cs = (nano >= 0) ? (uint8_t)(nano / 10000000) : 0;
  // ubx_cs が確定した直後のファームウェア時刻を記録する。
  // ubx_pvt_updated ブロックで記録するより遅延が少なく、パケット間の揺れを抑えられる。
  gnss_fix_millis = millis();

  // フィックスタイプ・フラグ（u-blox fixType: 0=NoFix,1=DR,2=2D,3=3D,4=GNSS+DR）
  uint8_t fixType   = p[20];
  bool    gnssFixOK = (p[21] & 0x01) != 0;
  uint8_t numSV     = p[23];

  // 位置（1e-7 度単位の int32）
  // 意図して直さない（2026-11-14 の監査）: (p[n]<<24) の符号ビットへの溢れは GCC では期待どおりに動く（下の velN なども同じ）
  int32_t lon  = (int32_t)(p[24]|(p[25]<<8)|(p[26]<<16)|(p[27]<<24));
  int32_t lat  = (int32_t)(p[28]|(p[29]<<8)|(p[30]<<16)|(p[31]<<24));
  int32_t hMSL = (int32_t)(p[36]|(p[37]<<8)|(p[38]<<16)|(p[39]<<24));  // mm above MSL

  // 水平・垂直精度推定値（bytes 40-43: hAcc mm、bytes 44-47: vAcc mm）
  ubx_hacc_mm   = (uint32_t)(p[40]|(p[41]<<8)|(p[42]<<16)|((uint32_t)p[43]<<24));
  ubx_vacc_mm   = (uint32_t)(p[44]|(p[45]<<8)|(p[46]<<16)|((uint32_t)p[47]<<24));
  ubx_gnssFixOK = gnssFixOK;
  own_time_watch(p, fixType, gnssFixOK, numSV);   // 時刻の飛びと、時刻を仲間へ渡してよいか（2026-11-14〜）

  // 速度（mm/s）・方向（1e-5 度）
  // velN (bytes 48-51) / velE (bytes 52-55): NED 水平速度。北・東が正。
  // velD (bytes 56-59): NED Down 方向（正=下降）→ 上昇正に反転して保存
  int32_t velN    = (int32_t)(p[48]|(p[49]<<8)|(p[50]<<16)|(p[51]<<24));
  int32_t velE    = (int32_t)(p[52]|(p[53]<<8)|(p[54]<<16)|(p[55]<<24));
  int32_t velD    = (int32_t)(p[56]|(p[57]<<8)|(p[58]<<16)|(p[59]<<24));
  int32_t gSpeed  = (int32_t)(p[60]|(p[61]<<8)|(p[62]<<16)|(p[63]<<24));
  int32_t headMot = (int32_t)(p[64]|(p[65]<<8)|(p[66]<<16)|(p[67]<<24));
  ubx_veln_mps  = velN * 1e-3f;   // mm/s → m/s（北正）
  ubx_vele_mps  = velE * 1e-3f;   // mm/s → m/s（東正）
  ubx_veld_mps  = -velD * 1e-3f;  // mm/s 下降正 → m/s 上昇正
  // 速度精度推定値（bytes 68-71: sAcc mm/s）
  ubx_sacc_mmps = (uint32_t)(p[68]|(p[69]<<8)|(p[70]<<16)|((uint32_t)p[71]<<24));
  // GPS 週内時刻（bytes 0-3: iTOW ms）。生 IMU ログとの時刻対応付けに使う。
  ubx_itow_ms   = (uint32_t)(p[0]|(p[1]<<8)|(p[2]<<16)|((uint32_t)p[3]<<24));

  // （生 IMU ログと姿勢 ESKF へは、この関数の頭で全部の測位を渡してある）

  // pDOP（0.01 スケール）
  uint16_t pDOP = (uint16_t)(p[76] | (p[77]<<8));
  gsa_pdop  = pDOP * 0.01f;

  // GSA 互換フィックスタイプ（1=NoFix, 2=2D, 3=3D）
  {
    static int prev_fixtype = 1;  // 前回のfixtype（遷移検出用）
    int new_fixtype;
    if      (fixType == 2)  new_fixtype = 2;
    else if (fixType >= 3)  new_fixtype = 3;
    else                    new_fixtype = 1;
    // no-fix → fix への遷移タイミングをSDに記録。
    // ★ 衛星数は stored_numsats ではなく **このパケットの numSV** を出すこと。
    //   stored_numsats への代入はこのブロックより後ろにあるので、ここで読むと
    //   **1 エポック前（= まだ no-fix だったとき）の値**が出る。fix 獲得の瞬間は
    //   ほぼ必ず 0 になり、ログが "fix=3 sats=0" という矛盾した見た目になっていた。
    // ★ fix の始まりは gnssFixOK のあるエポックで数える（2026-11-14、BUG-100）。位置を使う判定（ubx_pos_valid）と同じ。
    //   fixType が 2 以上でも gnssFixOK が 0 のエポックで数えると、起動 1 回きりの TTFF のログ（GNSS FIXED ... after boot）が
    //   使えない fix で早く出ていた。gsa_fixtype（画面・ログの fix の種類）は GNSS の申告のまま残す。
    const int ok_fixtype = gnssFixOK ? new_fixtype : 1;
    if (prev_fixtype <= 1 && ok_fixtype >= 2) {
      // 起動後最初の fix だけ、起動からの秒数を添える。GNSS は本体と同じ +3V3 で
      // 電源が入るので、**電源を入れて起動したときはこれが TTFF**（AssistNow Autonomous が
      // 効けば数秒、効かなければ 20 秒台）。USB からの書き込み直後のように GNSS の電源が
      // 切れていなかった起動では、GNSS は既に測位しているので 1 秒前後になる。
      // 後ろに時計の生死と、SD の航法データベースを戻した結果を添える（gnss_dbd_fix_tag。
      // 例 "rtc=lost dbd=40/52 resend=52/52 time=14.2s"）。BT1 が切れていた起動の TTFF を、戻したかどうかで比べるため。
      static bool first_fix_logged = false;
      if (!first_fix_logged) {
        first_fix_logged = true;
        ana_fix_report_pending = true;
        char tag[96];
        gnss_dbd_fix_tag(tag, sizeof(tag));
        enqueueTask(createLogSdfTask("GNSS FIXED fix=%d sats=%d hAcc=%.1fm %.1fs after boot %s",
          new_fixtype, (int)numSV, ubx_hacc_mm / 1000.0f, millis() / 1000.0f, tag));
      } else {
        enqueueTask(createLogSdfTask("GNSS FIXED fix=%d sats=%d hAcc=%.1fm",
          new_fixtype, (int)numSV, ubx_hacc_mm / 1000.0f));
      }
    }
    prev_fixtype  = ok_fixtype;
    gsa_fixtype   = new_fixtype;
  }

  ubx_pos_valid = (fixType >= 2) && gnssFixOK;
  ubx_pvt_valid = true;

  if (ubx_pos_valid) {
    double new_lat = lat  * 1e-7;
    double new_lon = lon  * 1e-7;
    stored_latitude  = new_lat;
    stored_longitude = new_lon;
    stored_gnss_altitude  = hMSL * 1e-3;  // mm → m
  }

  stored_gs         = gSpeed * 1e-3f;  // mm/s → m/s
  double trk        = headMot * 1e-5;  // 1e-5 deg → deg
  if (trk <   0)  trk += 360.0;
  if (trk >= 360) trk -= 360.0;
  stored_truetrack  = trk;
  stored_numsats    = numSV;
  stored_fixtype    = ubx_pos_valid ? 2 : 0;
  gsa_numsat        = numSV;

  ubx_pvt_updated   = true;
}

// UBX-NAV-SAT (class=0x01, id=0x35) ハンドラー
// 各衛星の gnssId, svId, cno, elev, azim を satellites[] 配列に格納する。
// svUsed フラグが立っている衛星の PRN を gsa_prns[] に記録する。
// QZSS の衛星ごとの状態を log.txt に出す（2026-11-14〜）。QZSS が受かっているのにどの GNSS 基板でも一度も測位に使われない
// （GNSS DETAIL 1 ではフッターの赤の塗りつぶし＝仰角・方位が出ない）理由を見るためのもの。NAV-SAT の flags をそのまま出す:
//   J<番号>:c<C/N0>,e<仰角。-- は GNSS が軌道を知らない>,q<qualityInd 0 無信号 1 探索 2 捕捉 3 使えない 4 符号 5〜7 符号と搬送波>,
//   h<health 0 不明 1 健全 2 不健全>,o<orbitSource 0 なし 1 放送暦 2 アルマナック 3 Offline 4 ANA 5〜7 その他>,
//   E<放送暦あり>A<アルマナックあり>,U<測位に使った>
// 10 分ごとの `GNSS SVS used` と、最初の fix のあとの `GNSS ORBIT` のすぐ後に出す。1 行に入らなければ 2 行目へ
// （1 機 1 行にしないのは、10 機ぶんを一度にタスクキューへ積むと溢れうるため）。
struct QzssSv { uint8_t sv, cno; int8_t el; int16_t az; uint32_t flags; };
static QzssSv  s_qz[12];
static uint8_t s_qz_n = 0;
static void qzss_detail_log(const char* when, const char* ana) {
  if (s_qz_n == 0) {
    enqueueTask(createLogSdfTask("GNSS QZSS (%s, ana=%s): none in NAV-SAT", when, ana));
    return;
  }
  char line[230];
  int n = snprintf(line, sizeof(line), "GNSS QZSS (%s, ana=%s):", when, ana);
  for (uint8_t i = 0; i < s_qz_n; i++) {
    const QzssSv& q = s_qz[i];
    const bool pos = (q.el >= -90 && q.el <= 90) && !(q.el == 0 && q.az == 0);
    char el[6];
    if (pos) snprintf(el, sizeof(el), "%d", (int)q.el); else strcpy(el, "--");
    char tok[48];
    snprintf(tok, sizeof(tok), " J%u:c%u,e%s,q%lu,h%lu,o%lu,E%luA%lu,U%lu", (unsigned)q.sv, (unsigned)q.cno, el,
             (unsigned long)(q.flags & 0x07), (unsigned long)((q.flags >> 4) & 0x03), (unsigned long)((q.flags >> 8) & 0x07),
             (unsigned long)((q.flags >> 11) & 1), (unsigned long)((q.flags >> 12) & 1), (unsigned long)((q.flags >> 3) & 1));
    if (n + (int)strlen(tok) >= (int)sizeof(line)) {   // 入らない → ここまでを出して続きの行へ
      enqueueTask(createLogSdfTask("%s", line));
      n = snprintf(line, sizeof(line), "GNSS QZSS (%s, cont):", when);
    }
    n += snprintf(line + n, sizeof(line) - n, "%s", tok);
  }
  enqueueTask(createLogSdfTask("%s", line));
}

static void handle_navsat(const uint8_t *p, uint16_t len) {
  if (len < 8) return;
  uint8_t numSvs = p[5];
  if ((uint16_t)(8 + numSvs * 12) > len) numSvs = (len - 8) / 12;

  // gsa_prns をリセットして使用中衛星 PRN を再構築
  int prn_idx = 0;
  for (int i = 0; i < GSA_MAX_PRN; i++) gsa_prns[i] = 0;
  // 軌道の出どころ（AssistNow Autonomous の効き具合）を数え直す
  uint8_t n_ana_data = 0, n_ana_orbit = 0, n_eph_orbit = 0, n_alm_orbit = 0;
  // 測位に使っている衛星を GNSS の種類ごとに数える（QZSS が使われているかを log.txt で見るため。2026-11-13〜）
  uint8_t u_gps = 0, u_gal = 0, u_bds = 0, u_qzss = 0, u_glo = 0, seen_qzss = 0;
  const unsigned long now = millis();
  bool seen[MAX_SATELLITES] = {};
  s_qz_n = 0;   // この NAV-SAT の QZSS（qzss_detail_log 用）

  for (int s = 0; s < numSvs; s++) {
    const uint8_t *sv = p + 8 + s * 12;
    uint8_t gnssId = sv[0];
    uint8_t svId   = sv[1];
    uint8_t cno    = sv[2];
    int8_t  elev   = (int8_t)sv[3];
    int16_t azim   = (int16_t)(sv[4] | (sv[5] << 8));
    uint32_t flags = (uint32_t)(sv[8]|(sv[9]<<8)|(sv[10]<<16)|(sv[11]<<24));
    bool svUsed    = (flags & 0x08) != 0;  // bit3=svUsed

    if (svId == 0) continue;

    // flags bit8-10 orbitSource（1=放送暦 / 2=アルマナック / 4=AssistNow Autonomous）、bit14 aopAvail
    const uint8_t orbitSource = (flags >> 8) & 0x07;
    if (flags & (1UL << 14)) n_ana_data++;
    if (orbitSource == 4)    n_ana_orbit++;
    if (orbitSource == 1)    n_eph_orbit++;
    if (orbitSource == 2)    n_alm_orbit++;

    if (svUsed) {
      switch (gnssId) {
        case 0: u_gps++;  break;
        case 2: u_gal++;  break;
        case 3: u_bds++;  break;
        case 5: u_qzss++; break;
        case 6: u_glo++;  break;
        default: break;   // SBAS（1）などは数えない
      }
    }
    if (gnssId == 5 && cno > 0) seen_qzss++;   // 受かっている（C/N0 が 0 でない）QZSS
    if (gnssId == 5 && s_qz_n < sizeof(s_qz) / sizeof(s_qz[0])) s_qz[s_qz_n++] = { svId, cno, elev, azim, flags };

    // gnssId → satelliteType 変換
    int satType;
    switch (gnssId) {
      case 0: satType = SATELLITE_TYPE_GPS;     break;
      case 1: satType = SATELLITE_TYPE_SBAS;    break;   // 2026-11-14 まではグレー（種類不明）で出ていた
      case 2: satType = SATELLITE_TYPE_GALILEO; break;
      case 3: satType = SATELLITE_TYPE_BEIDOU;  break;
      case 5: satType = SATELLITE_TYPE_QZSS;    break;
      case 6: satType = SATELLITE_TYPE_GLONASS; break;
      default: satType = SATELLITE_TYPE_UNKNOWN; break;
    }

    // 同じ衛星（PRN と星座が一致）が既にあればそこを上書きし、無ければ最初の空き枠に入れる。
    // ★ 1 ループで「一致 || PRN==0」と書くと、手前に空き枠（removeStaleSatellites() で
    //   PRN=0 になった枠）があるときに奥の既存エントリより先に空き枠へ入れてしまい、
    //   同じ衛星が二重に入って 64 枠を使い切る（WARN:sat full）。
    int slot = -1;
    for (int j = 0; j < MAX_SATELLITES; j++) {
      if (satellites[j].PRN == svId && satellites[j].satelliteType == satType) {
        slot = j;
        break;
      }
      if (slot < 0 && satellites[j].PRN == 0) {
        slot = j;
      }
    }
    if (slot >= 0) {
      const bool is_new = (satellites[slot].PRN == 0);
      satellites[slot].PRN           = svId;
      // 仰角・方位。UBX の仕様では仰角が ±90 の外なら「不明」で、そのとき方位も不明。
      // 仰角・方位がどちらも 0 のときも不明として扱う（実在の衛星がちょうど真北の地平線に
      // いることはまず無い）。どちらの形で来ても、星座画面で 1 点に重ならないように。
      // ★ 1.02 までは仰角だけ範囲を見て、不明のときの方位 0 をそのまま入れていた。
      //   星座画面で軌道の分からない衛星が全部同じ点（方位 0・地平線）に重なっていた。
      // 不明でも、前に分かっていた衛星はその位置のまま（衛星は 1 分に 0.5° ほどしか動かない）。
      const bool pos_ok = (elev >= -90 && elev <= 90) && (azim >= 0 && azim < 360) &&
                          !(elev == 0 && azim == 0);
      if (pos_ok) {
        satellites[slot].elevation = elev;
        satellites[slot].azimuth   = azim;
        satellites[slot].posKnown  = true;
      } else if (is_new) {
        satellites[slot].elevation = 0;
        satellites[slot].azimuth   = 0;
        satellites[slot].posKnown  = false;
      }
      // 同一 NAV-SAT 内で同じ (svId, satType) が複数回出た場合（GLONASS 未識別 svId=255 等）は高い方の C/N0 を残す
      if (cno <= 99) {
        if (!seen[slot] || (int)cno > satellites[slot].SNR) satellites[slot].SNR = cno;
      } else if (!seen[slot]) {
        satellites[slot].SNR = 0;
      }
      satellites[slot].satelliteType = satType;
      satellites[slot].lastReceived  = now;
      seen[slot]                     = true;
    } else {
      // 衛星ごとにログを積むと、1 メッセージで 20 スロットのタスクキューを溢れさせて
      // 他のタスクを落としてしまう（キュー満杯は USERLED 点灯として現れる）。10 秒に 1 回に制限する。
      static unsigned long last_satfull_log = 0;
      if (now - last_satfull_log > 10000) {
        last_satfull_log = now;
        enqueueTask(createLogSdfTask("WARN:sat full svId=%d gnss=%d", svId, gnssId));
      }
    }
    // 使用中衛星を gsa_prns[] に記録（最大 GSA_MAX_PRN 個）
    if (svUsed && prn_idx < GSA_MAX_PRN) gsa_prns[prn_idx++] = svId;
  }
  // 今回の NAV-SAT に載っていなかった衛星は枠を空ける（古い C/N0 が追尾数・平均に残るのと、
  // 30 秒以内に衛星が入れ替わったときの枠不足を防ぐ。UBX-NAV-SAT は 1 パケットに全衛星が載る）。
  for (int j = 0; j < MAX_SATELLITES; j++) {
    if (!seen[j] && satellites[j].PRN != 0) {
      satellites[j].PRN = 0;
      satellites[j].SNR = 0;
    }
  }
  ana_data_svs  = n_ana_data;
  ana_orbit_svs = n_ana_orbit;
  eph_orbit_svs = n_eph_orbit;
  if (ana_fix_report_pending) {
    // 最初の fix で何の軌道を使っていたか。ANA が多ければ AssistNow Autonomous が効いた。
    // fix から最大 10 秒後の値なので、放送暦に切り替わり始めた衛星も混ざりうる。
    ana_fix_report_pending = false;
    // ALM はアルマナックで軌道を出している衛星（測位には使えない。どこを探すかの手がかり）。
    // 後ろの used は測位に使っている衛星の数（G=GPS E=Galileo B=BeiDou Q=QZSS R=GLONASS）と、この起動の ANA（2026-11-13〜）。
    enqueueTask(createLogSdfTask("GNSS ORBIT after 1st fix: ANA=%d EPH=%d ALM=%d (ANA data %d SVs) "
      "used G%u E%u B%u Q%u R%u (QZSS seen %u) ana=%s",
      n_ana_orbit, n_eph_orbit, n_alm_orbit, n_ana_data,
      u_gps, u_gal, u_bds, u_qzss, u_glo, seen_qzss, ana_mode_str()));
    qzss_detail_log("1st fix", ana_mode_str());
  }
  // QZSS を航法に使っているか（2026-11-13〜）。SPG 5.10 はコールドスタートのあと ANA が有効だと QZSS を使わないので、
  // コールドのときは ANA を切った（gnss_ana_boot_tick）。本当に使われるようになったかを log.txt で確かめるための 2 種類の行:
  //   ・起動して最初に QZSS を使った時点（1 回だけ。NAV-SAT は普段 10 秒に 1 回なので 10 秒刻み）
  //   ・GNSS_SVS_LOG_INTERVAL_MS ごとの使用衛星数（`QZSS seen` が 1 以上なのに Q0 が続けば、受かっているのに使っていない）
  {
    static bool qzss_first_logged = false;
    if (!qzss_first_logged && u_qzss > 0) {
      qzss_first_logged = true;
      enqueueTask(createLogSdfTask("GNSS QZSS first used %.1fs after boot (Q%u of %u seen, ana=%s)",
        now / 1000.0f, u_qzss, seen_qzss, ana_mode_str()));
    }
    static unsigned long svs_window_ms = 0;
    if (svs_window_ms == 0) {
      svs_window_ms = now ? now : 1;   // 最初の窓は NAV-SAT の受信開始から数える
    } else if (now - svs_window_ms >= GNSS_SVS_LOG_INTERVAL_MS) {
      svs_window_ms = now;
      enqueueTask(createLogSdfTask("GNSS SVS used G%u E%u B%u Q%u R%u (QZSS seen %u) ana=%s",
        u_gps, u_gal, u_bds, u_qzss, u_glo, seen_qzss, ana_mode_str()));
      qzss_detail_log("10min", ana_mode_str());
    }
  }
  ubx_sat_updated = true;
}

// UBX-NAV-DOP (class=0x01, id=0x04, payload=18 bytes) ハンドラー
// PDOP / HDOP / VDOP を更新し、10 秒に 1 回 SD ログに保存する。
static void handle_navdop(const uint8_t *p, uint16_t len) {
  if (len < 18) return;
  gsa_pdop = (uint16_t)(p[6]  | (p[7]  << 8)) * 0.01f;
  gsa_hdop = (uint16_t)(p[12] | (p[13] << 8)) * 0.01f;
  gsa_vdop = (uint16_t)(p[10] | (p[11] << 8)) * 0.01f;
  // 10 秒に 1 回 Acc 情報を SD ログに保存（衛星0件=明らかに屋内の場合はスキップ）
  static unsigned long last_dop_log = 0;
  if (millis() - last_dop_log >= 10000) {
    last_dop_log = millis();
    if (stored_numsats > 0) {
      enqueueTask(createLogSdfTask("ACC hAcc=%.1fm vAcc=%.1fm sAcc=%.2fm/s fix=%d sats=%d",
        ubx_hacc_mm / 1000.0f, ubx_vacc_mm / 1000.0f, ubx_sacc_mmps / 1000.0f,
        gsa_fixtype, stored_numsats));
    }
  }
}

// UBX-NAV-AOPSTATUS (class=0x01, id=0x60, payload=16 bytes) ハンドラー
// AssistNow Autonomous が本当に有効か（useAOP）と、予測を計算中か（status≠0）を受ける。
// 計算中は GNSS の消費電流が増える（u-blox は量を公表していない。時間は数秒、まれに
// 60 秒超）ので、計算していた時間を積算して GNSS_ANA_LOG_INTERVAL_MS ごとに log.txt へ残す。
static void handle_navaopstatus(const uint8_t *p, uint16_t len) {
  if (len < 16) return;
  const uint32_t now = millis();
  // 前回からの間隔を「前回の状態」で積算する。途切れたあとの 1 回目は 2 秒で頭打ちにして、
  // 受信が止まっていた間をまるごと計算中に数えないようにする（通常は 1Hz で届く）。
  if (ana_busy && ana_last_ms != 0) {
    const uint32_t dt = now - ana_last_ms;
    ana_busy_ms += (dt < 2000) ? dt : 2000;
  }
  ana_last_ms = now;
  ana_state   = (p[4] & 0x01) ? 1 : 0;
  ana_busy    = (p[5] != 0);

  static uint32_t window_start_ms = 0;
  if (window_start_ms == 0) window_start_ms = now;   // 最初の窓は受信開始から数える
  if (now - window_start_ms >= GNSS_ANA_LOG_INTERVAL_MS) {
    enqueueTask(createLogSdfTask("GNSS ANA use=%d data=%d orbANA=%d orbEPH=%d busy=%lus/%lus",
      (int)ana_state, ana_data_svs, ana_orbit_svs, eph_orbit_svs,
      (unsigned long)(ana_busy_ms / 1000), (unsigned long)((now - window_start_ms) / 1000)));
    ana_busy_ms     = 0;
    window_start_ms = now;
  }
}


// ---- UBX-MON-RF (class=0x0A, id=0x38) ----
// ★ debug/v7-noise-test（GNSS 干渉試験）から移した。受けた値は 60 秒ごとの `grf` 行（gnss_log_rf_minute）に出す。
// Header: version(1), nBlocks(1), reserved(2) = 4 bytes
// Block 0: blockId(1), flags(1), antStatus(1), antPower(1), postStatus(4),
//          reserved1(4), noisePerMS(2), agcCnt(2), jamInd(1),
//          ofsI(1), magI(1), ofsQ(1), magQ(1), reserved2(3) = 24 bytes
static GnssMonRf s_mon_rf = {};

// ---- GNSS の受信状態の 1 分まとめ（log.txt の `grf` 行）----
// ★ 2026-11 の GNSS 干渉試験（v7 と v7.1 の比較。焼損した v7 の主基板だけ CW のバーストが出ていた）のために作った行。
//   **並びを変えたら Re:PONS の log.txt の表示（tools/repons/logview.js の logScanLine）も合わせること。**
//   MON-RF が届くたび（1 秒に 1 回）に 1 つ数え、60 秒ログ（.ino の periodic_log_tick）が
//   gnss_log_rf_minute() で 1 行にして空にする。どちらも Core0。
//   C/N0 と追尾数は NAV-SAT の値。ナビ画面では NAV-SAT が 10 秒に 1 回なので、12 秒以内に届いた衛星を数える。
//   値はすべて自機の GNSS（ミラー中も送信機の値ではない）。リプレイ中は実 GNSS を読まないので数えない。
struct GnssRfMinute {
  uint16_t n;          // 数えた MON-RF の数（60 前後。大きく少なければ MON-RF が止まっていた＝GNSS のリセットなど）
  uint16_t jam50;      // jamInd >= 50 だった数（CW のバースト。干渉試験の物差し）
  uint8_t  jmax;       // jamInd の最大
  uint16_t agc_min, agc_max;
  uint32_t agc_sum, noise_sum;
  float    cno4_sum, cnoall_sum;
  uint16_t cno_n;      // C/N0 を足した数（衛星が 1 つも無い回は足さない）
  uint32_t trk_sum;    // 追尾していた衛星（C/N0 > 0）の数の和
  uint32_t used_sum;   // 測位に使っていた衛星（NAV-PVT の numSV）の数の和
  uint16_t fix_n;      // Fix していた数
};
static GnssRfMinute s_rfmin = {};
// GNSS DETAIL 3 用の直近の値（gnss_rf_now()。2026-11-14〜）。s_rfmin は 1 分ごとに空にするので別に持つ。
static uint64_t s_jam_bits  = 0;   // MON-RF ごとに 1 ビット（jamInd >= 50 なら 1）。新しいものが下位
static uint8_t  s_jam_n     = 0;   // ためた数（60 まで）
static float    s_rf_cno4   = 0.0f, s_rf_cnoall = 0.0f;
static uint8_t  s_rf_trk    = 0;

static void rf_minute_add() {
  const unsigned long now = millis();
  uint8_t snr[MAX_SATELLITES];
  uint8_t k = 0;
  for (int i = 0; i < MAX_SATELLITES; i++) {
    if (satellites[i].PRN != 0 && satellites[i].SNR > 0 && now - satellites[i].lastReceived <= 12000)
      snr[k++] = (uint8_t)satellites[i].SNR;
  }
  float cno4 = 0.0f, cnoall = 0.0f;
  if (k > 0) {
    // 大きい順に並べる（多くて 64 個。1 秒に 1 回なので単純な挿入で足りる）
    for (uint8_t i = 1; i < k; i++) {
      const uint8_t v = snr[i];
      int j = i - 1;
      while (j >= 0 && snr[j] < v) { snr[j + 1] = snr[j]; j--; }
      snr[j + 1] = v;
    }
    uint32_t s4 = 0, sa = 0;
    for (uint8_t i = 0; i < k; i++) { sa += snr[i]; if (i < 4) s4 += snr[i]; }
    cno4   = (float)s4 / (k < 4 ? k : 4);
    cnoall = (float)sa / k;
  }
  const bool fix = (stored_fixtype >= 1);

  s_jam_bits = (s_jam_bits << 1) | (s_mon_rf.jamInd >= 50 ? 1ULL : 0ULL);
  if (s_jam_n < 60) s_jam_n++;
  s_rf_cno4 = cno4; s_rf_cnoall = cnoall; s_rf_trk = k;

  GnssRfMinute& m = s_rfmin;
  if (m.n == 0) { m.agc_min = 0xFFFF; m.agc_max = 0; }
  m.n++;
  if (s_mon_rf.jamInd >= 50) m.jam50++;
  if (s_mon_rf.jamInd > m.jmax) m.jmax = s_mon_rf.jamInd;
  m.agc_sum   += s_mon_rf.agcCnt;
  if (s_mon_rf.agcCnt < m.agc_min) m.agc_min = s_mon_rf.agcCnt;
  if (s_mon_rf.agcCnt > m.agc_max) m.agc_max = s_mon_rf.agcCnt;
  m.noise_sum += s_mon_rf.noisePerMS;
  if (k > 0) { m.cno4_sum += cno4; m.cnoall_sum += cnoall; m.cno_n++; }
  m.trk_sum   += k;
  m.used_sum  += (uint32_t)stored_numsats;
  if (fix) m.fix_n++;

#if GNSS_RF_LOG_RAW
  // 1 秒ごとの生の行。列は干渉試験の NT_DAT から試験の列（段・送信・AUX・音）を抜いたもの:
  // 時刻, 使用衛星, 追尾衛星, Fix, C/N0 上位4, C/N0 全体, AGC, 雑音, jamInd, ofsI, magI, ofsQ, magQ, MON-RF の数
  enqueueTask(createLogSdfTask("GRF:%lu,%d,%u,%d,%.1f,%.1f,%u,%u,%u,%d,%u,%d,%u,%lu",
    (unsigned long)now, (int)stored_numsats, (unsigned)k, fix ? 1 : 0, cno4, cnoall,
    (unsigned)s_mon_rf.agcCnt, (unsigned)s_mon_rf.noisePerMS, (unsigned)s_mon_rf.jamInd,
    (int)s_mon_rf.ofsI, (unsigned)s_mon_rf.magI, (int)s_mon_rf.ofsQ, (unsigned)s_mon_rf.magQ,
    (unsigned long)s_mon_rf.count));
#endif
}

static void handle_mon_rf(const uint8_t *p, uint16_t len) {
  if (len < 4) return;
  const uint8_t nBlocks = p[1];
  if (nBlocks < 1 || len < 4 + 24) return;

  const uint8_t *b = p + 4;  // block 0 (L1 band)
  s_mon_rf.jammingState   = b[1] & 0x03;
  s_mon_rf.noisePerMS     = (uint16_t)(b[12] | ((uint16_t)b[13] << 8));
  s_mon_rf.agcCnt         = (uint16_t)(b[14] | ((uint16_t)b[15] << 8));
  s_mon_rf.jamInd         = b[16];
  s_mon_rf.ofsI           = (int8_t)b[17];
  s_mon_rf.magI           = b[18];
  s_mon_rf.ofsQ           = (int8_t)b[19];
  s_mon_rf.magQ           = b[20];
  s_mon_rf.valid          = true;
  s_mon_rf.lastReceivedMs = millis();
  s_mon_rf.count++;
  rf_minute_add();
}

GnssMonRf get_gnss_mon_rf() {
  return s_mon_rf;
}

GnssRfNow gnss_rf_now() {
  GnssRfNow r = {};
  r.valid  = s_mon_rf.valid && (millis() - s_mon_rf.lastReceivedMs) < 5000UL;
  r.jam    = s_mon_rf.jamInd;
  r.noise  = s_mon_rf.noisePerMS;
  r.agc    = s_mon_rf.agcCnt;
  r.n      = s_jam_n;
  r.jam50  = (uint8_t)__builtin_popcountll(s_jam_bits & ((1ULL << s_jam_n) - 1ULL));   // s_jam_n は 60 まで
  r.cno4   = s_rf_cno4;
  r.cnoall = s_rf_cnoall;
  r.trk    = s_rf_trk;
  return r;
}

// UBX フレーム送信ヘルパー（Fletcher-8 チェックサム自動付加）
// ★ 先に gnss_dbd_finish_tx()。航法データベースのフレームを書きかけていたら書き切る（割り込むと両方捨てられる）。
static void ubx_send_packet(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
  gnss_dbd_finish_tx();
  GNSS_SERIAL.write(0xB5);
  GNSS_SERIAL.write(0x62);
  GNSS_SERIAL.write(cls);
  GNSS_SERIAL.write(id);
  GNSS_SERIAL.write((uint8_t)(len & 0xFF));
  GNSS_SERIAL.write((uint8_t)((len >> 8) & 0xFF));
  uint8_t cka = cls, ckb = cls;
  cka += id;  ckb += cka;
  cka += (uint8_t)(len & 0xFF);         ckb += cka;
  cka += (uint8_t)((len >> 8) & 0xFF);  ckb += cka;
  for (uint16_t i = 0; i < len; i++) {
    GNSS_SERIAL.write(payload[i]);
    cka += payload[i];
    ckb += cka;
  }
  GNSS_SERIAL.write(cka);
  GNSS_SERIAL.write(ckb);
}
void gnss_ubx_send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
  ubx_send_packet(cls, id, payload, len);
}
// UBX-CFG-MSG（06 01）: NAV のメッセージ（class 01）を「epochs 回の測位に 1 回」出させる
static void ubx_cfg_msg_rate(uint8_t nav_id, uint8_t epochs) {
  const uint8_t pl[3] = { 0x01, nav_id, epochs };
  ubx_send_packet(0x06, 0x01, pl, sizeof(pl));
}

// CFG-ANA-USE_ANA を RAM と BBR に書く（gnss_setup_impl の ⑦ の UBLOX_CFG_ANA_ON / OFF と同じ中身）。返事は待たない。
static void ana_send_valset(bool on) {
  const uint8_t valset[9] = { 0x00, 0x03, 0x00, 0x00, 0x01, 0x00, 0x23, 0x10, (uint8_t)(on ? 0x01 : 0x00) };
  ubx_send_packet(0x06, 0x8A, valset, sizeof(valset));
}
// gnss_ana_boot_tick() が送った CFG-ANA の結果を 1 行残す（ACK / NAK を受けたとき、返事が来なかったとき）
static void ana_boot_log(const char* result) {
  if (s_ana_mode == ANA_MODE_ON) {
    enqueueTask(createLogSdfTask("GNSS ANA on for this boot (%s): %s",
                                 s_rtc_alive_on_boot ? "rtc alive on boot" : "rtc lost on boot = cold start, GNSS_ANA_OFF_ON_COLD=0", result));
  } else if (s_ana_mode == ANA_MODE_OFF_TEST) {
    enqueueTask(createLogSdfTask("GNSS ANA off for this boot (cold-start test PONS:DBD; "
                                 "SPG 5.10 does not use QZSS after a cold start with ANA): %s", result));
  } else {
    enqueueTask(createLogSdfTask("GNSS ANA off for this boot (rtc lost on boot = cold start; "
                                 "SPG 5.10 does not use QZSS after a cold start with ANA): %s", result));
  }
}

// --- 起動時に GNSS の衛星系の設定（CFG-SIGNAL）を読んで log.txt に残し、決めた形に書き直す（2026-11-13〜）---
// 2026-11-13 の log.txt で QZSS が 1 機も受かっていなかった（10 分ごとの `QZSS seen 0`）。BeiDou も使っていない（B0）。
// SPG 5.10 の ANA の件（コールドスタートのあと ANA が有効だと QZSS を航法に使わない）は「受かっていても使わない」で、
// 受かってすらいない（C/N0 が 0）のとは症状が違う。それまでファームは CFG-SIGNAL を書いておらず、工場出荷の値か、
// 前に u-center などで BBR に書いた値（BT1 が生きている限り残る）のまま効いていた。
// 手順（gnss_sig_tick()。log.txt の `GNSS SIGNAL ...`、-- は返事に無かった鍵）:
//   ① RAM（いま効いている値）を読む
//   ② 決めた形と違う鍵だけを RAM に書く（ほかの設定と同じく RAM だけ。電源を切れば戻り、毎回の起動でここが書き直す）。
//      決めた形: QZSS（L1C/A）は入れる。BeiDou は settings.h の GNSS_BDS_B1I が 0（いま。2026-11-14 に B1I を試して使わないと決めた）なら
//      工場出荷の B1C・GLONASS のまま（RAM に前の B1I が残っていれば戻す）。1 なら B1I にして、同時に有効にできない B1C と GLONASS を切る。
//      M10 は 1 通の VALSET の中身をまとめて検査するので、B1I・B1C・GLONASS は必ず同じ 1 通で書く（別々に送ると途中の形が
//      「B1I と GLONASS が両方有効」になって断られる）。書いたら RAM を読み直して確かめる
//   ③ BBR（BT1 で残る値。書いていなければ「無い」と断られる）と Default（工場出荷）を読む。①と比べてどこで切られていたかが分かる
// ★ u-blox は CFG-SIGNAL を変えると GNSS 部を立ち上げ直す（測位をやり直す）。だから②は最初の NAV-PVT を待たずに始め、
//   ANA の設定（gnss_ana_boot_tick）・航法データベースの戻し・外からの時刻入れ（gnss_dbd.cpp）は ② が済むまで待たせる
//   （gnss_signal_cfg_settled()）。戻したデータや入れた時刻を立ち上げ直しで失わないため。切られていなければ何も書かない。
struct GnssSigKey { uint32_t key; const char* name; };
static const GnssSigKey GNSS_SIG_KEYS[] = {
  // 衛星系ごとの入り切り（CFG-SIGNAL-*_ENA。M10 のどの版にもある）
  { 0x1031001FUL, "GPS"  }, { 0x10310020UL, "SBAS" }, { 0x10310021UL, "GAL" },
  { 0x10310022UL, "BDS"  }, { 0x10310024UL, "QZSS" }, { 0x10310025UL, "GLO" },
  // 信号ごとの入り切り（GPS L1C/A・SBAS L1C/A・Galileo E1・BeiDou B1I / B1C・QZSS L1C/A / L1S・GLONASS L1）
  { 0x10310001UL, "L1CA" }, { 0x10310005UL, "SBAS-L1" }, { 0x10310007UL, "E1" },
  { 0x1031000DUL, "B1I"  }, { 0x1031000FUL, "B1C" },     { 0x10310012UL, "QZ-L1CA" },
  { 0x10310014UL, "QZ-L1S" }, { 0x10310018UL, "GLO-L1" },
};
enum : uint8_t { SIGK_BDS = 3, SIGK_QZSS = 4, SIGK_GLO = 5, SIGK_B1I = 9, SIGK_B1C = 10, SIGK_QZ_L1CA = 11 };   // 上の並びの添字
static const uint8_t  GNSS_SIG_NKEYS      = sizeof(GNSS_SIG_KEYS) / sizeof(GNSS_SIG_KEYS[0]);
static const uint8_t  GNSS_SIG_NGROUP     = 6;      // 先頭のこの数が衛星系ごと。信号の鍵を知らない版に断られたら、これだけで聞き直す
static const uint32_t GNSS_SIG_TIMEOUT_MS = 1500;   // 返事を待つ時間。来なければ "no answer" を残して次へ
enum : uint8_t { SIG_RAM = 0, SIG_ENABLE, SIG_RAM_AFTER, SIG_BBR, SIG_DEFAULT, SIG_DONE };
static uint8_t  s_sig_phase   = SIG_RAM;
static bool     s_sig_short   = false;  // 断られたので衛星系の 6 個だけで聞き直している
static uint32_t s_sig_wait_ms = 0;      // 送って返事を待っている間、送った millis()（0=待っていない）
static uint8_t  s_sig_en_n    = 0;      // ② で書く鍵の数（0 = 書かなくてよい）
static uint8_t  s_sig_en_idx[6];        // ② で書く鍵（GNSS_SIG_KEYS の添字）
static uint8_t  s_sig_en_val[6];        // ② で書く値（0 / 1）
static bool     s_sig_en_ack  = false;  // ② が ACK された

bool gnss_signal_cfg_settled() { return s_sig_phase > SIG_ENABLE; }

static uint8_t gnss_sig_layer() {
  return (s_sig_phase == SIG_BBR) ? 1 : (s_sig_phase == SIG_DEFAULT) ? 7 : 0;   // CFG-VALGET の layer（0=RAM、1=BBR、7=Default）
}
static const char* gnss_sig_layer_name() {
  switch (s_sig_phase) {
    case SIG_RAM:       return "ram";
    case SIG_RAM_AFTER: return "ram(after enable)";
    case SIG_BBR:       return "bbr";
    case SIG_DEFAULT:   return "default";
    default:            return "?";
  }
}

static void gnss_sig_mark_sent() {
  const uint32_t t = millis();
  s_sig_wait_ms = t ? t : 1;
}

static void gnss_sig_send_get() {
  const uint8_t n = s_sig_short ? GNSS_SIG_NGROUP : GNSS_SIG_NKEYS;
  uint8_t pl[4 + 4 * GNSS_SIG_NKEYS];
  pl[0] = 0x00;                              // version 0 = 問い合わせ
  pl[1] = gnss_sig_layer();
  pl[2] = 0x00; pl[3] = 0x00;                // position（先頭から）
  for (uint8_t i = 0; i < n; i++) {
    const uint32_t k = GNSS_SIG_KEYS[i].key;
    pl[4 + 4 * i + 0] = (uint8_t)(k);
    pl[4 + 4 * i + 1] = (uint8_t)(k >> 8);
    pl[4 + 4 * i + 2] = (uint8_t)(k >> 16);
    pl[4 + 4 * i + 3] = (uint8_t)(k >> 24);
  }
  ubx_send_packet(0x06, 0x8B, pl, (uint16_t)(4 + 4 * n));
  gnss_sig_mark_sent();
}

// ② CFG-VALSET（RAM だけ）で s_sig_en_idx の鍵に s_sig_en_val を書く（全部を 1 通で）
static void gnss_sig_send_enable() {
  uint8_t pl[4 + 5 * 6];
  pl[0] = 0x00;                              // version 0
  pl[1] = 0x01;                              // layers: RAM
  pl[2] = 0x00; pl[3] = 0x00;
  for (uint8_t i = 0; i < s_sig_en_n; i++) {
    const uint32_t k = GNSS_SIG_KEYS[s_sig_en_idx[i]].key;
    pl[4 + 5 * i + 0] = (uint8_t)(k);
    pl[4 + 5 * i + 1] = (uint8_t)(k >> 8);
    pl[4 + 5 * i + 2] = (uint8_t)(k >> 16);
    pl[4 + 5 * i + 3] = (uint8_t)(k >> 24);
    pl[4 + 5 * i + 4] = s_sig_en_val[i];
  }
  ubx_send_packet(0x06, 0x8A, pl, (uint16_t)(4 + 5 * s_sig_en_n));
  gnss_sig_mark_sent();
}

static void gnss_sig_advance() {
  s_sig_wait_ms = 0;
  s_sig_short   = false;
  switch (s_sig_phase) {
    case SIG_RAM:    s_sig_phase = (s_sig_en_n > 0) ? SIG_ENABLE : SIG_BBR;   break;
    case SIG_ENABLE: s_sig_phase = s_sig_en_ack ? SIG_RAM_AFTER : SIG_BBR;    break;
    case SIG_DONE:   break;
    default:         s_sig_phase++;                                          break;   // RAM_AFTER → BBR → DEFAULT → DONE
  }
}

// ② の結果を 1 行（ACK / NAK / 返事なし）
static void gnss_sig_enable_log(const char* result) {
  char keys[64];
  int n = 0;
  keys[0] = '\0';
  for (uint8_t i = 0; i < s_sig_en_n && n >= 0 && n < (int)sizeof(keys); i++) {
    n += snprintf(keys + n, sizeof(keys) - n, " %s=%u", GNSS_SIG_KEYS[s_sig_en_idx[i]].name, (unsigned)s_sig_en_val[i]);
  }
  enqueueTask(createLogSdfTask("GNSS SIGNAL set (RAM):%s: %s", keys, result));
}

// CFG-VALGET（06 8B）の返事。payload: version(1) layer(1) position(2)、続いて [鍵 4 バイト + 値] の並び。
// 値の長さは鍵の 28〜30 ビット（1=1 ビット（1 バイトで届く）、2=1、3=2、4=4、5=8 バイト）。
// 意図して直さない（2026-11-14 の監査）: 応答のレイヤー（p[1]）は見ない。1 つずつ問い合わせて返事を待つので取り違えない
static void handle_cfg_valget(const uint8_t *p, uint16_t len) {
  if (s_sig_wait_ms == 0 || s_sig_phase == SIG_ENABLE || s_sig_phase >= SIG_DONE || len < 4) return;
  int8_t val[GNSS_SIG_NKEYS];
  for (uint8_t i = 0; i < GNSS_SIG_NKEYS; i++) val[i] = -1;
  uint16_t idx = 4;
  while (idx + 4 <= len) {
    const uint32_t k = (uint32_t)p[idx] | ((uint32_t)p[idx + 1] << 8) |
                       ((uint32_t)p[idx + 2] << 16) | ((uint32_t)p[idx + 3] << 24);
    static const uint8_t SIZE_BYTES[8] = { 0, 1, 1, 2, 4, 8, 0, 0 };
    const uint8_t vlen = SIZE_BYTES[(k >> 28) & 0x07];
    if (vlen == 0 || idx + 4 + vlen > len) break;   // 知らない長さ・途中で切れている → そこまで
    for (uint8_t i = 0; i < GNSS_SIG_NKEYS; i++) {
      if (GNSS_SIG_KEYS[i].key == k) { val[i] = (int8_t)(p[idx + 4] & 0x01); break; }
    }
    idx += 4 + vlen;
  }
  char line[200];
  int n = snprintf(line, sizeof(line), "GNSS SIGNAL %s:", gnss_sig_layer_name());
  for (uint8_t i = 0; i < GNSS_SIG_NKEYS && n > 0 && n < (int)sizeof(line); i++) {
    const char* sep = (i == GNSS_SIG_NGROUP) ? " |" : "";
    if (val[i] < 0) n += snprintf(line + n, sizeof(line) - n, "%s %s=--", sep, GNSS_SIG_KEYS[i].name);
    else            n += snprintf(line + n, sizeof(line) - n, "%s %s=%d", sep, GNSS_SIG_KEYS[i].name, (int)val[i]);
  }
  enqueueTask(createLogSdfTask("%s%s", line, s_sig_short ? " (group keys only)" : ""));
  if (s_sig_phase == SIG_RAM) {
    // ② 決めた形と違うと読めた鍵だけ書く（-- は分からないので触らない）
    s_sig_en_n = 0;
    auto want = [&](uint8_t k, uint8_t v) {
      if (val[k] >= 0 && val[k] != (int8_t)v && s_sig_en_n < sizeof(s_sig_en_idx)) {
        s_sig_en_idx[s_sig_en_n] = k;
        s_sig_en_val[s_sig_en_n] = v;
        s_sig_en_n++;
      }
    };
    want(SIGK_BDS, 1);
#if GNSS_BDS_B1I
    // B1I・B1C が読めたときだけ切り替える（衛星系の 6 個だけで聞き直した版では信号の鍵が分からないので、工場出荷のまま）
    if (val[SIGK_B1I] >= 0 && val[SIGK_B1C] >= 0) {
      want(SIGK_B1I, 1);
      want(SIGK_B1C, 0);
      want(SIGK_GLO, 0);
    }
#else
    // USB 書き換え等で GNSS の電源が切れず RAM に前回の B1I=1 / B1C=0 / GLO=0 が残っていた場合も工場出荷（B1I=0, B1C=1, GLO=1）へ戻す。
    // 最初から工場出荷の状態なら val と一致するので何も送らない。
    if (val[SIGK_B1I] >= 0 && val[SIGK_B1C] >= 0) {
      want(SIGK_B1I, 0);
      want(SIGK_B1C, 1);
      want(SIGK_GLO, 1);
    } else if (val[SIGK_B1I] == 0) {
      want(SIGK_B1I, 1);
    }
#endif
    want(SIGK_QZSS, 1);
    want(SIGK_QZ_L1CA, 1);
  }
  gnss_sig_advance();
}

// ACK-ACK / ACK-NAK のうち、起動時の CFG-SIGNAL の読み書きに対するもの。process_ubx の ACK の枝から呼ぶ。
//   ② の CFG-VALSET（06 8A）: ACK で読み直しへ、NAK（組み合わせを受け付けなかった）ならそのまま ③ へ。
//   CFG-VALGET（06 8B）の NAK: 信号の鍵を知らない版かもしれないので、まず衛星系の 6 個だけで聞き直す。
//     それも断られたら、その層には 1 つも書かれていない（BBR ではふつう）か読めない。読めたときは返事（06 8B）が来るので ACK は見ない。
static void gnss_sig_on_ack(bool ack, uint8_t cls, uint8_t id) {
  if (s_sig_wait_ms == 0 || cls != 0x06) return;
  if (s_sig_phase == SIG_ENABLE) {
    if (id != 0x8A) return;
    s_sig_en_ack = ack;
    gnss_sig_enable_log(ack ? "ack" : "NAK");
    gnss_sig_advance();
    return;
  }
  if (id != 0x8B || ack) return;
  if (!s_sig_short) {
    s_sig_short   = true;
    s_sig_wait_ms = 0;      // 次の gnss_sig_tick() で聞き直す
    return;
  }
  enqueueTask(createLogSdfTask("GNSS SIGNAL %s: NAK (no CFG-SIGNAL keys in this layer)", gnss_sig_layer_name()));
  gnss_sig_advance();
}

// GNSS が設定を失って送り直した（gnss_ubx_watchdog）ら、①〜③ をやり直す（工場出荷に戻っているので）
static uint32_t s_sig_frames0 = 0;   // 読み直しを始めたときの ubx_frames（これより増えたら UBX が来ている。BUG-99）
static void gnss_sig_restart() {
  s_sig_frames0 = ubx_frames;
  s_sig_phase   = SIG_RAM;
  s_sig_short   = false;
  s_sig_wait_ms = 0;
  s_sig_en_n    = 0;
  s_sig_en_ack  = false;
}

// MON-RF 出力設定 (rate: 何秒に 1 回か。1=1Hz、0=停止。航法の周期ではなく秒で数える)
void gnss_enable_mon_rf(uint8_t rate) {
  // ① CFG-VALSET (Protocol 27+)
  // Key: CFG_MSGOUT_UBX_MON_RF_UART1 (0x2091035A), layer=RAM(0x01)
  const uint8_t valset[9] = {
    0x00, 0x01, 0x00, 0x00,
    0x5A, 0x03, 0x91, 0x20,
    rate
  };
  ubx_send_packet(0x06, 0x8A, valset, sizeof(valset));

  // ② CFG-MSG (従来互換)
  const uint8_t msg_cmd[3] = { 0x0A, 0x38, rate };
  ubx_send_packet(0x06, 0x01, msg_cmd, sizeof(msg_cmd));
}

// UBX バイナリフレームを 1 バイトずつ処理するステートマシン。
// B5 62 ヘッダーを検出し、クラス・ID・ペイロードを組み立ててチェックサムを確認する。
// チェックサム OK でハンドラーを呼び出し、last_nmea[] にラベルを記録する。
static void process_ubx(uint8_t b) {
  switch (ubx_state) {
    case UBX_SYNC1:
      if (b == 0xB5) ubx_state = UBX_SYNC2;
      break;
    case UBX_SYNC2:
      // ★ 0xB5 が続いたら SYNC2 のまま（直前のゴミの 0xB5 のあとの本物の B5 62 を落とさない。2026-11-14、BUG-97）
      ubx_state = (b == 0x62) ? UBX_CLASS_ST : (b == 0xB5 ? UBX_SYNC2 : UBX_SYNC1);
      break;
    case UBX_CLASS_ST:
      ubx_cls = b;
      ubx_cka_acc = b; ubx_ckb_acc = b;  // Fletcher-8 初期化
      ubx_state = UBX_ID_ST;
      break;
    case UBX_ID_ST:
      ubx_msgid = b;
      ubx_cka_acc += b; ubx_ckb_acc += ubx_cka_acc;
      ubx_state = UBX_LEN1_ST;
      break;
    case UBX_LEN1_ST:
      ubx_paylen = b;
      ubx_cka_acc += b; ubx_ckb_acc += ubx_cka_acc;
      ubx_state = UBX_LEN2_ST;
      break;
    case UBX_LEN2_ST:
      ubx_paylen |= ((uint16_t)b << 8);
      ubx_cka_acc += b; ubx_ckb_acc += ubx_cka_acc;
      ubx_payidx = 0;
      // ★ バッファより長いと言うフレームは化けた長さとみなして捨て、同期を探し直す（2026-11-14、BUG-97）。
      //   以前はそのまま最大 65535 バイト（38400bps で約 17 秒）を読み捨てるまで次のフレームを拾えなかった。
      //   本物でこれより長いフレームは使っていない（入れても切れて使えない）。
      if (ubx_paylen > UBX_PAYLOAD_BUF_SIZE) { ubx_state = UBX_SYNC1; break; }
      ubx_state  = (ubx_paylen == 0) ? UBX_CKA_ST : UBX_PAYLOAD_ST;
      break;
    case UBX_PAYLOAD_ST:
      if (ubx_payidx < UBX_PAYLOAD_BUF_SIZE) ubx_buf[ubx_payidx] = b;
      ubx_payidx++;
      ubx_cka_acc += b; ubx_ckb_acc += ubx_cka_acc;
      if (ubx_payidx >= ubx_paylen) ubx_state = UBX_CKA_ST;
      break;
    case UBX_CKA_ST:
      ubx_rx_cka = b;  // 受信 CK_A を一時保存
      ubx_state  = UBX_CKB_ST;
      break;
    case UBX_CKB_ST: {
      ubx_state = UBX_SYNC1;
      if (ubx_rx_cka != ubx_cka_acc || b != ubx_ckb_acc) {
        ubx_ck_errors++;
        #ifdef DEBUG_GBX_NMEA
        // チェックサム NG: クラス・ID と期待値を出力
        static unsigned long last_ckerr_log = 0;
        if (millis() - last_ckerr_log > 2000) {
          last_ckerr_log = millis();
          Serial.print("[UBX] CK NG cls="); Serial.print(ubx_cls, HEX);
          Serial.print(" id="); Serial.print(ubx_msgid, HEX);
          Serial.print(" len="); Serial.print(ubx_paylen);
          Serial.print(" exp="); Serial.print(ubx_cka_acc, HEX); Serial.print("/"); Serial.print(ubx_ckb_acc, HEX);
          Serial.print(" got="); Serial.print(ubx_rx_cka, HEX); Serial.print("/"); Serial.println(b, HEX);
        }
        #endif
        break;
      }
      // チェックサム OK: タイムスタンプ更新 + ハンドラー呼び出し
      gnss_connection = true;
      uint16_t used_len = (ubx_paylen < UBX_PAYLOAD_BUF_SIZE) ? ubx_paylen : UBX_PAYLOAD_BUF_SIZE;
      // 航法データベース（gnss_dbd.cpp）へも渡す。拾うのは MGA-DBD / MGA-ACK / SEC-UNIQID / MON-VER / NAV-ORB だけ。
      gnss_dbd_on_ubx(ubx_cls, ubx_msgid, ubx_buf, used_len);
      if (ubx_cls == 0x01) {
        if (ubx_msgid == 0x07) {
          // NAV-PVT: 位置・速度・時刻を解析
          handle_navpvt(ubx_buf, used_len);
          snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR,
            "UBX-NAV-PVT fix=%d sv=%d lat=%.5f", gsa_fixtype, stored_numsats, stored_latitude);
          #ifdef DEBUG_GBX_NMEA
          // デバッグ: 5秒に1回 NAV-PVT の主要値を出力
          {
            static unsigned long last_pvt_dbg = 0;
            if (millis() - last_pvt_dbg > 5000) {
              last_pvt_dbg = millis();
              Serial.print("[UBX] NAV-PVT fix="); Serial.print(gsa_fixtype);
              Serial.print(" sv="); Serial.print(stored_numsats);
              Serial.print(" lat="); Serial.print(stored_latitude, 6);
              Serial.print(" lon="); Serial.print(stored_longitude, 6);
              Serial.print(" alt="); Serial.print(stored_gnss_altitude, 1);
              Serial.print(" gs="); Serial.print(stored_gs, 2);
              Serial.print("m/s hdg="); Serial.print(stored_truetrack, 1);
              Serial.print(" time="); Serial.print(ubx_hour); Serial.print(":"); Serial.print(ubx_min); Serial.print(":"); Serial.print(ubx_sec);
              Serial.print(" valid="); Serial.print(ubx_date_valid?"D":"d"); Serial.println(ubx_time_valid?"T":"t");
              Serial.print(" hAcc="); Serial.print(ubx_hacc_mm); Serial.print("mm gnssOK="); Serial.println(ubx_gnssFixOK?"Y":"N");
            }
          }
          #endif
        } else if (ubx_msgid == 0x35) {
          // NAV-SAT: 衛星情報を解析。★ 8 バイト未満（頭すら無い）なら衛星の表には触らない（BUG-73。下のログも
          //   ubx_buf[5] を読む）。フレームの数え方（下の last_nmea_time・ubx_frames）は変えないので、ここで break しない
          if (used_len >= 8) {
            removeStaleSatellites();
            handle_navsat(ubx_buf, used_len);
            #ifdef DEBUG_GBX_NMEA
            {
              static unsigned long last_sat_dbg = 0;
              if (millis() - last_sat_dbg > 10000) {
                last_sat_dbg = millis();
                Serial.print("[UBX] NAV-SAT numSvs="); Serial.println(ubx_buf[5]);
              }
            }
            #endif
            snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR, "UBX-NAV-SAT svs=%d", ubx_buf[5]);
          } else {
            snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR, "UBX-NAV-SAT short len=%u", (unsigned)used_len);
          }
        } else if (ubx_msgid == 0x04) {
          // NAV-DOP: 精度低下率を解析
          handle_navdop(ubx_buf, used_len);
          #ifdef DEBUG_GBX_NMEA
          {
            static unsigned long last_dop_dbg = 0;
            if (millis() - last_dop_dbg > 10000) {
              last_dop_dbg = millis();
              Serial.print("[UBX] NAV-DOP P="); Serial.print(gsa_pdop, 2);
              Serial.print(" H="); Serial.print(gsa_hdop, 2);
              Serial.print(" V="); Serial.println(gsa_vdop, 2);
            }
          }
          #endif
          snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR,
            "UBX-NAV-DOP P=%.1f H=%.1f V=%.1f", gsa_pdop, gsa_hdop, gsa_vdop);
        } else if (ubx_msgid == 0x60) {
          // NAV-AOPSTATUS: AssistNow Autonomous の有効・計算中
          handle_navaopstatus(ubx_buf, used_len);
          snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR,
            "UBX-NAV-AOPSTATUS use=%d busy=%d", (int)ana_state, (int)ana_busy);
        } else {
          #ifdef DEBUG_GBX_NMEA
          Serial.print("[UBX] unknown NAV cls=01 id="); Serial.print(ubx_msgid, HEX);
          Serial.print(" len="); Serial.println(ubx_paylen);
          #endif
          snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR,
            "UBX-%02X-%02X len=%d", ubx_cls, ubx_msgid, ubx_paylen);
        }
      } else if (ubx_cls == 0x05) {
        // ACK-ACK (01) / ACK-NAK (00)
        // 起動時に gnss_ana_boot_tick() が送った CFG-VALSET（06 8A）の返事。起動後に VALSET を送る口はほかに
        // gnss_sig_tick() の BeiDou・QZSS の有効化だけで、こちらが済んでから ANA を送るので重ならない
        // （NAV-SAT のレート切替は CFG-MSG = 06 01）。
        if (s_ana_ack_wait_ms != 0 && used_len >= 2 && ubx_buf[0] == 0x06 && ubx_buf[1] == 0x8A) {
          s_ana_ack_wait_ms = 0;
          ana_boot_log(ubx_msgid == 0x01 ? "ack" : "NAK");
        }
        // 起動時に gnss_sig_tick() が送った CFG-SIGNAL の読み書き（VALGET 06 8B・VALSET 06 8A）。ANA の VALSET とは時刻が重ならない
        // （ANA は gnss_signal_cfg_settled() を待ってから送る）
        if (used_len >= 2) gnss_sig_on_ack(ubx_msgid == 0x01, ubx_buf[0], ubx_buf[1]);
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] "); Serial.print((ubx_msgid==0x01)?"ACK-ACK":"ACK-NAK");
        Serial.print(" for cls="); Serial.print((used_len>=1?ubx_buf[0]:0), HEX);
        Serial.print(" id="); Serial.println((used_len>=2?ubx_buf[1]:0), HEX);
        #endif
        snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR,
          "%s %02X%02X", (ubx_msgid==0x01)?"UBX-ACK-ACK":"UBX-ACK-NAK",
          (used_len>=1?ubx_buf[0]:0), (used_len>=2?ubx_buf[1]:0));
      } else if (ubx_cls == 0x06 && ubx_msgid == 0x8B) {
        // CFG-VALGET の返事（起動時に CFG-SIGNAL を読んだもの。gnss_sig_tick()）
        handle_cfg_valget(ubx_buf, used_len);
        snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR, "UBX-CFG-VALGET len=%d", ubx_paylen);
      } else if (ubx_cls == 0x0A) {
        // MON (Monitoring) クラス
        if (ubx_msgid == 0x38) {
          handle_mon_rf(ubx_buf, used_len);   // MON-RF: RF フロントエンドの状態
          snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR,
            "UBX-MON-RF jam=%u agc=%u noise=%u",
            (unsigned)s_mon_rf.jamInd, (unsigned)s_mon_rf.agcCnt, (unsigned)s_mon_rf.noisePerMS);
        } else {
          snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR,
            "UBX-MON-%02X len=%d", ubx_msgid, ubx_paylen);
        }
      } else {
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] frame cls="); Serial.print(ubx_cls, HEX);
        Serial.print(" id="); Serial.print(ubx_msgid, HEX);
        Serial.print(" len="); Serial.println(ubx_paylen);
        #endif
        snprintf(last_nmea[stored_nmea_index], NMEA_MAX_CHAR,
          "UBX-%02X-%02X len=%d", ubx_cls, ubx_msgid, ubx_paylen);
      }
      last_nmea_time[stored_nmea_index] = millis();
      stored_nmea_index = (stored_nmea_index + 1) % MAX_LAST_NMEA;
      ubx_frames++;
      break;
    }
    default:
      ubx_state = UBX_SYNC1;
      break;
  }
}

// --- リプレイモード ---
// replaymode_gnssoff = true の時、実 GNSS の代わりに SD の飛行 CSV を再生する。
bool replaymode_gnssoff = false;
// 再生を始めてから、再生した日時を log.txt に残したか（再生のたびに 1 回。以前は起動から 1 回だけだった）
static bool s_replay_time_logged = false;
static bool     s_replay_wait_init = false;   // 選び直したファイルを Core1 が開くのを待っている（BUG-105）
static uint32_t s_replay_wait_seq  = 0;       // そのときの replay_init_seq
static uint32_t s_replay_rows_pass = 0;       // 今回の周回で再生した行の数（0 のまま末尾＝再生できるものが無い。BUG-104）

// 最後に再生した CSV 行。imu.cpp / airdata.cpp のセンサ値オーバーライドから参照される。
static ReplayRow replay_last_row;
static bool replay_last_valid = false;

// --- 再生時計（Core0 専用）---
// 実時間ではなく「仮想の再生経過時間」を積算する方式にしている。
// 毎回の経過分に倍率を掛けて足すため、再生速度の変更も一時停止も、
// 時刻の飛びを起こさずに途中で行える。
static uint32_t replay_virtual_ms = 0;   // 再生開始からの仮想経過時間 [ms]
static uint32_t replay_last_tick  = 0;   // 前回積算したときの millis()
static uint32_t replay_seen_seq   = 0;   // 確認済みの replay_init_seq
static bool     replay_paused     = false;
// 最後に反映した方位の行の再生時刻（CSV の時刻。行の t_ms）[ms]。旋回角速度の窓の時刻に使う
// （get_gnss_course_ms()）。millis() で数えると x2 / x20 で deg/s が 2 倍 / 20 倍に出る。
static uint32_t replay_course_t_ms = 0;

// 再生の一時停止／再開。設定画面など地図以外を表示している間は停止させる。
// 一時停止中は仮想時刻を進めないだけなので、再開すると続きから再生される。
bool replay_is_paused() { return replay_paused; }
void replay_set_paused(bool paused) {
  replay_paused = paused;
}

// リプレイ中で、かつ CSV にその項目の列が存在する場合のみ true。
// （v5 のデータは高度・上昇率・気圧の列を持たないので false になり実センサ値へフォールバックする）
bool replay_has_value(uint16_t havebit) {
  return replaymode_gnssoff && replay_last_valid && (replay_last_row.have & havebit);
}
float replay_get_kf_altitude() { return replay_last_row.kf_altitude; }
// 一時停止中は上昇率 0 を返す。停止中は新しい行が適用されないため、
// そのままだと最後に読んだ行の上昇率が保持され続け、バリオが鳴りっぱなしになる
// （特に下降側は連続音のため止まらない）。位置・高度・気圧は停止位置のまま保持する。
float replay_get_kf_vspeed()   { return replay_paused ? 0.0f : replay_last_row.kf_vspeed; }
float replay_get_pressure()    { return replay_last_row.pressure; }
float replay_get_voltage()     { return replay_last_row.voltage; }


// GNSS の時刻は UTC（協定世界時）で送られてくる。
// この関数で日本標準時（JST = UTC+9）に変換する。
// 日付またぎ・月またぎ・うるう年も正しく処理する。
void utcToJst(int *year, int *month, int *day, int *hour) {
  if(*month <= 0 || *month > 12){
    DEBUGW_P(20250424,"month invalid:");
    DEBUGW_PLN(20250424,*month);
    enqueueTask(createLogSdfTask("month invalid:%d",*month));
    return;
  }
  // Add 9 hours to convert UTC to JST
  *hour += 9;
  // Handle overflow of hours (24-hour format)
  if (*hour >= 24) {
      *hour -= 24;
      (*day)++;
  }
  // Handle overflow of days in each month
  int daysInMonth[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  // Check for leap year
  bool isLeapYear = ((*year % 4 == 0 && *year % 100 != 0) || (*year % 400 == 0));
  if (isLeapYear) {
      daysInMonth[1] = 29;
  }
  if (*day > daysInMonth[*month - 1]) {
      *day = 1;
      (*month)++;
  }
  // Handle overflow of months
  if (*month > 12) {
      *month = 1;
      (*year)++;
  }
}

// utcToJst() の逆変換（JST = UTC+9 → UTC）。
// PONS の飛行 CSV は JST で記録されているため、リプレイ時に ubx_* へ入れる前に UTC へ戻す。
// 日付またぎ・月またぎ・うるう年も正しく処理する。
void jstToUtc(int *year, int *month, int *day, int *hour) {
  if(*month <= 0 || *month > 12){
    DEBUGW_P(20260731,"month invalid:");
    DEBUGW_PLN(20260731,*month);
    return;
  }
  // Subtract 9 hours to convert JST to UTC
  *hour -= 9;
  if (*hour < 0) {
      *hour += 24;
      (*day)--;
  }
  // Handle underflow of days
  if (*day < 1) {
      (*month)--;
      if (*month < 1) {
          *month = 12;
          (*year)--;
      }
      int daysInMonth[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
      bool isLeapYear = ((*year % 4 == 0 && *year % 100 != 0) || (*year % 400 == 0));
      if (isLeapYear) {
          daysInMonth[1] = 29;
      }
      *day = daysInMonth[*month - 1];
  }
}

// i 番目に古い NMEA 文字列を返す（i=0 が最新）。
// last_nmea はリングバッファなので、stored_nmea_index を基準に逆算してインデックスを求める。
char* get_gnss_nmea(int i){
  int index = (stored_nmea_index-1-i)%MAX_LAST_NMEA;
  if(index < 0){
    index += MAX_LAST_NMEA;
  }
  return last_nmea[index];
}

// i 番目に古い NMEA の受信時刻を返す（i=0 が最新）。
unsigned long get_gnss_nmea_time(int i){
  int index = (stored_nmea_index-1-i)%MAX_LAST_NMEA;
  if(index < 0){
    index += MAX_LAST_NMEA;
  }
  return last_nmea_time[index];
}


// 30 秒以上 GSV を受信していない衛星を配列から削除する。
// 衛星が地平線以下に沈んだり、受信が途絶えた場合に古い情報が残らないようにするため。
void removeStaleSatellites() {
  unsigned long currentMillis = millis();
  for (int i = 0; i < MAX_SATELLITES; i++) {
    if (satellites[i].PRN != 0 && (currentMillis - satellites[i].lastReceived > 30000)) {
      satellites[i].PRN = 0;  // PRN を 0 にリセットして「空き」とみなす
    }
  }
}


// ゲッター
int      get_gnss_fixtype()    { return gsa_fixtype; }
float    get_gnss_pdop()       { return gsa_pdop; }
float    get_gnss_hdop()       { return gsa_hdop; }
float    get_gnss_vdop()       { return gsa_vdop; }
int      get_gsa_numsat()     { return gsa_numsat; }
int      get_gsa_prn(int i)   { return (i >= 0 && i < GSA_MAX_PRN) ? gsa_prns[i] : 0; }
uint32_t get_gnss_hacc_mm() {
  if (link_mirror_active()) return link_get_hacc_mm();
  return ubx_hacc_mm;                                      // hAcc（水平精度推定値, mm）
}
uint32_t get_gnss_vacc_mm()    { return ubx_vacc_mm; }    // vAcc（垂直精度推定値, mm）
uint32_t get_gnss_sacc_mmps()  { return ubx_sacc_mmps; }  // sAcc（速度精度推定値, mm/s）
float    get_gnss_veld_mps()   { return ubx_veld_mps; }  // GNSS 垂直速度（上昇正, m/s）
// 測位エポック（iTOW, ms）。ミラーは通さない — これは**自機の受信機**が
// いつ測位したかであり、同じ観測の二重利用を防ぐためだけに使う。
uint32_t get_gnss_itow_ms()    { return ubx_itow_ms; }   // NAV-PVT iTOW（GPS 週内時刻, ms）
// AssistNow Autonomous の状態（GNSS DETAIL 3 用）。どれも**自機の GNSS** の値。
int  get_gnss_ana_state()      { return ana_state; }
bool get_gnss_ana_busy()       { return ana_busy; }
int  get_gnss_ana_data_svs()   { return ana_data_svs; }
int  get_gnss_ana_orbit_svs()  { return ana_orbit_svs; }
bool get_gnss_ana_off_cold()    { return s_ana_mode == ANA_MODE_OFF_COLD || s_ana_mode == ANA_MODE_OFF_TEST; }

// 机の上のコールドスタートの試験（gnss_dbd.cpp の PONS:DBD,COLD / COLDONLY）で、GNSS をリセットする前に呼ぶ（2026-11-14〜）。
// 本物のコールドの起動（BT1 が切れていた。gnss_ana_boot_tick）と同じく、**その起動の間 ANA を切る**（RAM と BBR）。
// それまでは試験でも ANA は有効のままで、SPG 5.10 の「ANA が有効だとコールドスタートのあと QZSS を使わない」に当たり、
// 本物のコールドの起動と条件が違っていた。v7.1 の GNSS 基板 b（B386598FAF54）が QZSS を一度も追わない件を、
// ANA を切ったコールドスタート（COLDONLY ならデータベースも戻さない）で抜けられるか試すのにも使う。
// リセットは GNSS だけ（resetMode=0x02）なので RAM の設定は残る。次の普通の起動（時計が生きている）で ANA は有効に戻る。
// 戻り値: いま切った（返事は ana_boot_log() が log.txt に残す）。設定で切ってある・すでに切ってあるときは false。
bool gnss_ana_off_for_cold_test() {
  if (!GNSS_ANA_OFF_ON_COLD) return false;   // 2026-11-14〜 既定はコールドでも切らない（本物のコールドの起動と同じにそろえる）
  if (!GNSS_USE_ANA || s_ana_mode == ANA_MODE_OFF_SETTING) return false;
  if (s_ana_mode == ANA_MODE_OFF_COLD || s_ana_mode == ANA_MODE_OFF_TEST) return false;
  s_ana_mode = ANA_MODE_OFF_TEST;   // まだ決めていない起動（最初の NAV-PVT の前）でも、gnss_ana_boot_tick は上書きしない
  ana_send_valset(false);
  const uint32_t t = millis();
  s_ana_ack_wait_ms = t ? t : 1;
  return true;
}
bool get_gnss_fixok() {
  if (link_mirror_active()) return link_get_fix_ok();
  return ubx_gnssFixOK;                                    // gnssFixOK フラグ
}
// 自機の GNSS の fix と高度（ミラー・デモの差し替えを通さない生の値）。GNSS の時刻の助け合い（link_assist.cpp。
// 2026-11-13〜）が、自分の時刻を仲間へ渡してよいかに使う。受信機はミラー中 get_gnss_fixok() が機体の値になるため。
// ★ リプレイ中は ubx_* / stored_* が CSV の値なので、呼ぶ側が除く（link_rf_suppressed()）。
bool   gnss_own_fixok()    { return ubx_gnssFixOK; }
double gnss_own_altitude() { return stored_gnss_altitude; }
// 自機の GNSS の時刻の精度 [ns]（NAV-PVT tAcc。まだ NAV-PVT が来ていなければ 0xFFFFFFFF）。リプレイ中は呼ぶ側が除く
uint32_t gnss_own_tacc_ns() { return ubx_tacc_ns; }

// GSV（Satellites in View）NMEA 文を手動パースして satellites[] 配列に衛星情報を格納する。



// GNSS モジュールを「位置取得優先モード」に切り替える。
// GSV（衛星情報）出力を停止することで NMEA の量を減らし、位置・速度の更新レートを上げる。
// 設定画面の GNSS 詳細からメインマップへ戻る際に呼ばれる。
// いま GNSS に頼んでいる NAV-SAT は 1Hz か（false = 0.1Hz）。設定を送り直すと ④ の 0.1Hz に戻るので、
// 星座画面や干渉試験が上げていたら送り直したあとに戻す（gnss_setup_impl）。
static bool s_navsat_1hz = false;

void gnss_getposition_mode() {
  s_navsat_1hz = false;
  // ナビ画面では NAV-SAT を 0.1Hz（10秒に1回）に落としてトラフィックを抑制
  // （ubx_cfg_msg_rate → ubx_send_packet が、航法データベースのフレームを書きかけていたら先に書き切る）
  ubx_cfg_msg_rate(0x35, GNSS_EPOCHS_01HZ);
}

// GNSS モジュールを「星座表示モード」に切り替える。
// GSV を有効化して衛星の仰角・方位・SNR を表示できるようにする。
// GNSS 詳細画面に入る際に呼ばれる。
void gnss_constellation_mode() {
  s_navsat_1hz = true;
  // 星座画面では NAV-SAT を 1Hz に上げて衛星情報をリアルタイム更新
  ubx_cfg_msg_rate(0x35, GNSS_EPOCHS_1HZ);
}

int setupcounter = 1;  // gnss_setup() の呼び出し回数（1=初回、2以降=リトライ）
uint32_t gnss_current_baudrate = 0;  // GNSS シリアルの現在ボーレート（gnss_setup() で更新）
uint32_t get_gnss_baudrate() { return gnss_current_baudrate; }

// UBX フレームを1パケットずつ読み、ACK-ACK なら true を返す。
// NAV-PVT など非 ACK パケットはヘッダ・ペイロード・チェックサムを
// 丸ごと読み飛ばすため、固定バッファに収まらない問題が起きない。
// ★ 待ちの間も IMU を引き取る（CLAUDE.md「IMU の読み出しを飢えさせない」）。
//   GNSS が居ないと 1 回 600ms 空振りし、起動時に 7 回続く。
// ★ ACK-ACK / ACK-NAK のペイロード（どのメッセージへの返事か）を、送ったものの (cls, id) と照らし合わせる（BUG-70）。
//   違うものへの返事（遅れて来た前のコマンドの ACK、起動時に別に送った ANA の ACK など）は読み飛ばして待ち続ける。
//   チェックサムも確かめる（化けたフレームを返事と取らない）。
//   ただし同じ種類（CFG-MSG どうし・CFG-VALSET どうし）が続く手順では見分けられない。返事は数十 ms で来るので、
//   待ち（300〜600ms）を越えて遅れることはまずない。
static bool ubxWaitAck(uint32_t timeout_ms, uint8_t exp_cls, uint8_t exp_id) {
  unsigned long t0 = millis();
  uint8_t  state = 0, cls = 0, id = 0, ck_a = 0, ck_b = 0, rx_a = 0;
  uint8_t  pl[2] = {0, 0};
  uint16_t paylen = 0, payidx = 0;
  while (millis() - t0 < timeout_ms) {
    imu_service_if_due();
    if (!GNSS_SERIAL.available()) continue;
    uint8_t b = GNSS_SERIAL.read();
    // ★ 届いたバイトとして数える（2026-11-14、BUG-98）。設定の送り直し（gnss_setup_impl）の間は返事をここで読むので、
    //   数えないと送り直しが長引いたとき get_gnss_connection() が切れ、偽の「GNSS connection LOST」が出ていた
    gnss_last_byte_ms = millis();
    if (state >= 2 && state <= 6) { ck_a += b; ck_b += ck_a; }   // Fletcher（cls から payload の終わりまで）
    switch (state) {
      case 0: state = (b == 0xB5) ? 1 : 0; break;
      case 1: state = (b == 0x62) ? 2 : (b == 0xB5 ? 1 : 0);
              ck_a = ck_b = 0; break;
      case 2: cls = b;   state = 3; break;
      case 3: id  = b;   state = 4; break;
      case 4: paylen = b; state = 5; break;
      case 5: paylen |= ((uint16_t)b << 8); payidx = 0; pl[0] = pl[1] = 0;
              if (paylen > UBX_PAYLOAD_BUF_SIZE) { state = 0; break; }   // 化けた長さ（本体のパーサと同じ。BUG-97）
              state = (paylen > 0) ? 6 : 7; break;
      case 6: if (payidx < 2) pl[payidx] = b;
              if (++payidx >= paylen) state = 7; break;  // ペイロード（先頭 2 バイトだけ覚えて読み飛ばし）
      case 7: rx_a = b; state = 8; break;                 // ck_a
      case 8: state = 0;                                  // ck_b → フレーム完了
              if (rx_a != ck_a || b != ck_b) break;      // 化けている
              if (cls != 0x05 || paylen < 2 || pl[0] != exp_cls || pl[1] != exp_id) break;   // ほかへの返事
              if (id == 0x01) return true;                // ACK-ACK
              if (id == 0x00) return false;               // ACK-NAK
              break;
    }
  }
  return false;  // タイムアウト
}

// 設定を送る途中の待ち（delay の代わり）。★ GNSS が設定を失ったときは飛行中にも送り直すので、
// 待ちの間も IMU を引き取る（CLAUDE.md「IMU の読み出しを飢えさせない」。1 秒空くと SCH16T を
// 途絶と誤判定する。起動時にしか送らなかった頃は delay() で済んでいた）。
static void gnss_cfg_wait(uint32_t ms) {
  const unsigned long t0 = millis();
  while (millis() - t0 < ms) imu_service_if_due();
}

// gnss_setup() の設定コマンドのうち、ACK が返らなかったものを表す内部ビット。
// RELEASE ではシリアルのデバッグ出力が消えるため、結果は log.txt に残す。
enum {
  GNSS_CFGNG_RATE = 0x01,  // CFG-RATE（GNSS_NAV_RATE_HZ）
  GNSS_CFGNG_PVT  = 0x02,  // NAV-PVT 出力
  GNSS_CFGNG_SAT  = 0x04,  // NAV-SAT 出力
  GNSS_CFGNG_DOP  = 0x08,  // NAV-DOP 出力
  GNSS_CFGNG_NAV5 = 0x10,  // CFG-NAV5 Airborne<1g
  GNSS_CFGNG_ANA  = 0x20,  // CFG-ANA-USE_ANA（AssistNow Autonomous）
  GNSS_CFGNG_AOPS = 0x40,  // NAV-AOPSTATUS 出力
  GNSS_CFGNG_ACKAID = 0x80, // CFG-NAVSPG-ACKAIDING（航法データベースを戻すときの 1 通ごとの返事）
};
// 起動画面の GNSS の OK/NG（gnss_cfg_ok）に数えるのはここまで。
// AssistNow Autonomous は起動を速くするだけで、通らなくても航法は今までどおりなので
// NG にしない（結果は log.txt の同じ行に残る）。
static const uint8_t GNSS_CFGNG_ESSENTIAL =
  GNSS_CFGNG_RATE | GNSS_CFGNG_PVT | GNSS_CFGNG_SAT | GNSS_CFGNG_DOP | GNSS_CFGNG_NAV5;

// GNSS モジュール（u-blox SAM-M10Q）とのシリアル接続を確立する。
// UBX が途絶えると gnss_loop() の見張り（gnss_ubx_watchdog）から再び呼ばれる。
//
//   send_config = true（1回目と、GNSS が設定を失ったとき）: 工場デフォルトの 9600bps で開き、
//           UBX-CFG-PRT で 38400bps・UBX 出力のみに切り替えたうえで NAV-PVT / NAV-SAT / NAV-DOP /
//           CFG-NAV5 / AssistNow Autonomous（CFG-ANA）/ NAV-AOPSTATUS / MON-RF / ACKAIDING を設定し、
//           最後に GNSS の固有 ID と版をポールする（gnss_dbd_after_setup）。
//   send_config = false（バイトも届かないときの再試行）: ボーレートだけを交互に試す。設定コマンドは送らない。
//           偶数回 = 9600（工場出荷デフォルトのまま起動した場合）
//           奇数回 = 38400（CFG-PRT 設定済みのモジュールを掴み直す場合）
static void gnss_setup_impl(bool send_config) {
  last_gnss_setup_time = millis();
  ubx_state = UBX_SYNC1;   // 途中のフレームを持ち越さない（ポートを開き直すので続きは来ない。BUG-97）
  gnss_dbd_on_setup();   // 航法データベースの吸い出し・戻しの途中なら打ち切る（ポートを開き直すので返事が途切れる）
  DEBUG_P(20260307,"GNSS SETUP:setupcounter=");
  DEBUG_PLN(20260307,setupcounter);

  if(setupcounter != 1){
    GNSS_SERIAL.end();
  }
  GNSS_SERIAL.setTX(GNSS_TX);
  GNSS_SERIAL.setRX(GNSS_RX);

  // 設定を一式送る（1回目と、GNSS が設定を失ったとき）
  if(send_config){
      // 設定コマンドの結果。最後にまとめて log.txt へ残す。
      // 通らなかった設定は動作が静かに変わるだけで画面に出ないため、
      // ログが唯一の手掛かりになる（特に Airborne<1g）。
      uint8_t cfg_ng = 0;
      bool prt_ack = false, prt_nak = false;
      bool ana_sent = false, ana_on = false;   // ⑦ で CFG-ANA を送ったか・どちらを送ったか

      #ifdef DEBUG_GBX_NMEA
      Serial.println("[UBX] setup start");
      #endif
      GNSS_SERIAL.setFIFOSize(GNSS_SERIAL_FIFO_SIZE);  // 既定 32 では全く足りない（settings.h 参照）
      GNSS_SERIAL.begin(gnss_current_baudrate = 9600);  // u-blox 工場デフォルトは 9600bps
      #ifdef DEBUG_GBX_NMEA
      Serial.println("[UBX] opened 9600");
      #endif

      // ① UBX-CFG-PRT: UART1 を 38400bps・UBX 出力のみに変更（NMEA 無効化）
      {
        const unsigned char cmd[] = UBLOX_CFG_PRT_38400_UBXONLY;
        gnss_cfg_wait(50);  // なぜか必要（Do not delete without care.)
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] sending CFG-PRT (bytes=");
        Serial.print(sizeof(cmd)); Serial.println("):");
        #endif
        for (unsigned i = 0; i < sizeof(cmd); i++) {
          GNSS_SERIAL.write(cmd[i]);
          #ifdef DEBUG_GBX_NMEA
          Serial.print(cmd[i], HEX); Serial.print(" ");
          #endif
        }
        #ifdef DEBUG_GBX_NMEA
        Serial.println();
        #endif
      }
      // CFG-PRT の ACK は旧ボーレート（9600）で返ってくる
      gnss_cfg_wait(100);
      {
        // ACK を読み捨ててバッファをクリアする（機能的に必要）
        uint8_t ack_buf[32] = {};
        int ack_len = 0;
        unsigned long t = millis();
        while (millis() - t < 300 && ack_len < 32) {
          imu_service_if_due();
          if (GNSS_SERIAL.available()) ack_buf[ack_len++] = GNSS_SERIAL.read();
        }
        // 応答の判定は RELEASE でも行う（結果は最後のログ行に載せる）。
        // 無応答はボーレート切替が先に効いた場合にも起こるので失敗とは断定できない。
        for (int i = 0; i <= ack_len - 4; i++) {
          if (ack_buf[i]==0xB5 && ack_buf[i+1]==0x62 && ack_buf[i+2]==0x05) {
            if (ack_buf[i+3] == 0x01) prt_ack = true;
            if (ack_buf[i+3] == 0x00) prt_nak = true;
          }
        }
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] CFG-PRT resp ("); Serial.print(ack_len); Serial.print(" bytes): ");
        for (int i = 0; i < ack_len; i++) { Serial.print(ack_buf[i], HEX); Serial.print(" "); }
        Serial.println();
        if      (prt_ack) Serial.println("[UBX] CFG-PRT: ACK OK");
        else if (prt_nak) Serial.println("[UBX] CFG-PRT: NAK!");
        else              Serial.println("[UBX] CFG-PRT: no response (may be OK if baud change happened)");
        #endif
      }
      GNSS_SERIAL.end();
      gnss_cfg_wait(50);   // なぜか必要（Do not delete without care.)
      GNSS_SERIAL.begin(gnss_current_baudrate = 38400);
      #ifdef DEBUG_GBX_NMEA
      Serial.println("[UBX] reopened 38400");
      #endif

      // ② UBX-CFG-RATE: 測位レートを GNSS_NAV_RATE_HZ（4Hz = 250ms。2026-11-14 までは 2Hz = 500ms）に設定
      // Payload: measRate [ms], navRate=0x0001, timeRef=0x0001(GPS)
      {
        const uint16_t meas_ms = (uint16_t)(1000 / GNSS_NAV_RATE_HZ);
        const uint8_t pl[6] = { (uint8_t)(meas_ms & 0xFF), (uint8_t)(meas_ms >> 8), 0x01, 0x00, 0x01, 0x00 };
        gnss_cfg_wait(50);
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] sending CFG-RATE "); Serial.print(GNSS_NAV_RATE_HZ); Serial.println("Hz");
        #endif
        ubx_send_packet(0x06, 0x08, pl, sizeof(pl));
      }
      {
        // NAV-PVT など既存パケットを読み飛ばしながら ACK を待つ
        bool got_ack = ubxWaitAck(600, 0x06, 0x08);   // CFG-RATE
        if (!got_ack) cfg_ng |= GNSS_CFGNG_RATE;
        #ifdef DEBUG_GBX_NMEA
        if      (got_ack) Serial.println("[UBX] CFG-RATE: ACK OK");
        else              Serial.println("[UBX] CFG-RATE: no ACK");
        #endif
      }

      // ③ NAV-PVT を毎測位（GNSS_NAV_RATE_HZ）で出力
      #ifdef DEBUG_GBX_NMEA
      Serial.println("[UBX] sending ENABLE NAVPVT");
      #endif
      { const unsigned char cmd[] = UBLOX_ENABLE_NAVPVT;
        gnss_cfg_wait(50);
        for (unsigned i = 0; i < sizeof(cmd); i++) GNSS_SERIAL.write(cmd[i]); }
      {
        bool got_ack = ubxWaitAck(600, 0x06, 0x01);   // CFG-MSG
        if (!got_ack) cfg_ng |= GNSS_CFGNG_PVT;
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] NAVPVT enable: "); Serial.println(got_ack ? "ACK OK" : "no ACK");
        #endif
      }

      // ④ NAV-SAT を 0.1Hz（10秒に1回）で出力（ナビ画面用。星座画面では 1Hz に切替）
      #ifdef DEBUG_GBX_NMEA
      Serial.println("[UBX] sending NAVSAT 0.1Hz");
      #endif
      gnss_cfg_wait(50);
      ubx_cfg_msg_rate(0x35, GNSS_EPOCHS_01HZ);
      {
        bool got_ack = ubxWaitAck(600, 0x06, 0x01);   // CFG-MSG
        if (!got_ack) cfg_ng |= GNSS_CFGNG_SAT;
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] NAVSAT enable: "); Serial.println(got_ack ? "ACK OK" : "no ACK");
        #endif
      }

      // ⑤ NAV-DOP を 1Hz で出力
      #ifdef DEBUG_GBX_NMEA
      Serial.println("[UBX] sending ENABLE NAVDOP");
      #endif
      gnss_cfg_wait(50);
      ubx_cfg_msg_rate(0x04, GNSS_EPOCHS_1HZ);
      {
        bool got_ack = ubxWaitAck(600, 0x06, 0x01);   // CFG-MSG
        if (!got_ack) cfg_ng |= GNSS_CFGNG_DOP;
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] NAVDOP enable: "); Serial.println(got_ack ? "ACK OK" : "no ACK");
        #endif
      }
      // ⑥ CFG-NAV5: ダイナミックモデルを Airborne <1g に設定
      // パラグライダー/HPA は加速度が小さく <1g に収まる。
      // 地上制約（altitude snap）を除去し、高度追従精度を改善する。
      #ifdef DEBUG_GBX_NMEA
      Serial.println("[UBX] sending CFG-NAV5 Airborne<1g");
      #endif
      { const unsigned char cmd[] = UBLOX_CFG_NAV5_AIRBORNE1G;
        gnss_cfg_wait(50);
        for (unsigned i = 0; i < sizeof(cmd); i++) GNSS_SERIAL.write(cmd[i]); }
      {
        bool got_ack = ubxWaitAck(600, 0x06, 0x24);   // CFG-NAV5
        if (!got_ack) cfg_ng |= GNSS_CFGNG_NAV5;
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] CFG-NAV5 Airborne<1g: "); Serial.println(got_ack ? "ACK OK" : "no ACK");
        #endif
      }

      // ⑦ CFG-ANA-USE_ANA: AssistNow Autonomous の有効・無効
      //   GNSS_USE_ANA = 0 → いつも「無効」。★ 0 のときも「無効」を書き込む。BBR に残った以前の「有効」を消すため。
      //   GNSS_USE_ANA = 1 → BT1 が切れていた起動（コールドスタート）だけ「無効」、ほかは「有効」（2026-11-13〜。s_ana_mode のコメント）。
      //     起動時はまだ BT1 の生死が分からない（最初の NAV-PVT はこの関数の ACK 待ちが読み捨てる）ので、ここでは送らず
      //     gnss_ana_boot_tick() に任せる。送り直し（gnss_ubx_watchdog）のときは決まっているので、同じ方をここで送る。
      if (!GNSS_USE_ANA) {
        s_ana_mode = ANA_MODE_OFF_SETTING;
        ana_sent = true;  ana_on = false;
      } else if (s_ana_mode == ANA_MODE_ON || s_ana_mode == ANA_MODE_OFF_COLD) {
        ana_sent = true;  ana_on = (s_ana_mode == ANA_MODE_ON);
        if (s_ana_ack_wait_ms != 0) {   // 起動時に送った分の返事は、下の ACK 待ちが読み捨てる
          s_ana_ack_wait_ms = 0;
          ana_boot_log("answer lost (GNSS set up again)");
        }
      }
      if (ana_sent) {
        const unsigned char cmd_on[]  = UBLOX_CFG_ANA_ON;
        const unsigned char cmd_off[] = UBLOX_CFG_ANA_OFF;
        const unsigned char* cmd = ana_on ? cmd_on : cmd_off;
        gnss_cfg_wait(50);
        for (unsigned i = 0; i < sizeof(cmd_on); i++) GNSS_SERIAL.write(cmd[i]);
        bool got_ack = ubxWaitAck(600, 0x06, 0x8A);   // CFG-VALSET
        if (!got_ack) cfg_ng |= GNSS_CFGNG_ANA;
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] CFG-ANA-USE_ANA="); Serial.print(ana_on ? 1 : 0);
        Serial.print(": "); Serial.println(got_ack ? "ACK OK" : "no ACK");
        #endif
      }
      // ⑧ NAV-AOPSTATUS を 1Hz で出力（有効なときだけ。GNSS DETAIL 3 と log.txt 用）
      if (GNSS_USE_ANA) {
        { const uint8_t pl[] = UBLOX_AOPSTATUS_1HZ_PAYLOAD;
          gnss_cfg_wait(50);
          ubx_send_packet(0x06, 0x8A, pl, sizeof(pl)); }
        bool got_ack = ubxWaitAck(600, 0x06, 0x8A);   // CFG-VALSET
        if (!got_ack) cfg_ng |= GNSS_CFGNG_AOPS;
        #ifdef DEBUG_GBX_NMEA
        Serial.print("[UBX] NAV-AOPSTATUS 1Hz: "); Serial.println(got_ack ? "ACK OK" : "no ACK");
        #endif
      }

      // ⑨ MON-RF を 1Hz で出力（受信状態の 1 分まとめ `grf` 用）
      // ★ MON の出力の rate は航法の周期（GNSS_NAV_RATE_HZ）ではなく秒で数えるので、rate=1 で 1 秒に 1 回。
      // ★ 2 つのコマンド（CFG-VALSET と旧式の CFG-MSG）を送るので、返事も 2 つ待つ。片方だけ待つと
      //   残りの ACK が後ろに残る。どちらか一方が通れば出力される（届いた数は `grf` の n= に出る）。
      gnss_enable_mon_rf(1);
      {
        // 意図して直さない（2026-11-14 の監査）: ACK を 2 つ順に待つ。SAM-M10Q は両方に返事をするので取り違えない
        const bool ack1 = ubxWaitAck(300, 0x06, 0x8A);   // CFG-VALSET
        const bool ack2 = ubxWaitAck(300, 0x06, 0x01);   // CFG-MSG
        enqueueTask(createLogSdfTask("GNSS MON-RF 1Hz: VALSET=%s MSG=%s",
                                     ack1 ? "ack" : "no", ack2 ? "ack" : "no"));
      }

      // ⑩ CFG-NAVSPG-ACKAIDING（0x10110025）= 1、RAM のみ: GNSS へ入れた MGA の 1 通ごとに MGA-ACK を返させる。
      //   航法の設定ではない。SD に置いた航法データベースを戻すとき、1 通ずつ返事を待って送り、
      //   「時刻が無いので使えない」と断られた数を数えるため（gnss_dbd.cpp）。通らなくても航法は変わらないので NG にしない。
      #if GNSS_DBD_ENABLE
      {
        const uint8_t valset[9] = { 0x00, 0x01, 0x00, 0x00, 0x25, 0x00, 0x11, 0x10, 0x01 };
        gnss_cfg_wait(50);
        ubx_send_packet(0x06, 0x8A, valset, sizeof(valset));
        if (!ubxWaitAck(600, 0x06, 0x8A)) cfg_ng |= GNSS_CFGNG_ACKAID;   // CFG-VALSET
      }
      #endif

      // 送り直したときは、星座画面が上げていた NAV-SAT のレート（1Hz）へ戻す（④ は 0.1Hz で送るため）
      if (setupcounter != 1 && s_navsat_1hz) {
        gnss_cfg_wait(50);
        ubx_cfg_msg_rate(0x35, GNSS_EPOCHS_1HZ);
        (void)ubxWaitAck(300, 0x06, 0x01);   // CFG-MSG
      }

      // 設定結果を log.txt に 1 行だけ残す。
      // ACK が返らなかった場合、症状は「レートが半分」「方位の追従が鈍い」程度で
      // 画面には何も出ないため、後から原因に辿り着く唯一の手掛かりになる。
      {
        gnss_cfg_ok = ((cfg_ng & GNSS_CFGNG_ESSENTIAL) == 0);
        const char* prt = prt_nak ? "NAK" : (prt_ack ? "ack" : "none");
        // ANAlater = 起動時で、BT1 の生死が分かってから gnss_ana_boot_tick() が送る（結果は `GNSS ANA on/off for this boot` の行）
        const char* ana = !ana_sent ? "ANAlater" : (ana_on ? "ANA" : (GNSS_USE_ANA ? "ANAoff(cold)" : "ANAoff"));
        if (cfg_ng == 0) {
          enqueueTask(createLogSdfTask("GNSS CFG OK %dHz/PVT/SAT/DOP/Air1g/%s%s (prt=%s)", (int)GNSS_NAV_RATE_HZ, ana,
            GNSS_DBD_ENABLE ? "/AckAid" : "", prt));
        } else {
          enqueueTask(createLogSdfTask("GNSS CFG NO ACK:%s%s%s%s%s%s%s%s (prt=%s)",
            (cfg_ng & GNSS_CFGNG_RATE) ? " RATE"       : "",
            (cfg_ng & GNSS_CFGNG_PVT)  ? " NAVPVT"     : "",
            (cfg_ng & GNSS_CFGNG_SAT)  ? " NAVSAT"     : "",
            (cfg_ng & GNSS_CFGNG_DOP)  ? " NAVDOP"     : "",
            (cfg_ng & GNSS_CFGNG_NAV5) ? " AIRBORNE1G" : "",
            (cfg_ng & GNSS_CFGNG_ANA)  ? (ana_on ? " ANA" : " ANAOFF") : "",
            (cfg_ng & GNSS_CFGNG_AOPS) ? " AOPSTATUS"  : "",
            (cfg_ng & GNSS_CFGNG_ACKAID) ? " ACKAIDING" : "",
            prt));
        }
      }
      // GNSS チップの固有 ID と版をポールする（返事は gnss_loop() で受ける。ここより前の ACK 待ちは
      // 他のフレームを読み捨てるので、最後に送る）。
      gnss_dbd_after_setup();

      #ifdef DEBUG_GBX_NMEA
      Serial.println("[UBX] setup done");
      #endif

  }else{
    // u-blox リトライ: 設定コマンドは送らず baud 切替のみ試みる。
    // 偶数回=9600（工場出荷デフォルト）、奇数回=38400（CFG-PRT 設定済み想定）で交互に試す。
    if(setupcounter % 2 == 0){
      DEBUG_PLN(20251025,"UBX retry: 9600bps (factory default)");
      GNSS_SERIAL.setFIFOSize(GNSS_SERIAL_FIFO_SIZE);
      GNSS_SERIAL.begin(gnss_current_baudrate = 9600);
    }else{
      DEBUG_PLN(20251025,"UBX retry: 38400bps (UBX mode)");
      GNSS_SERIAL.setFIFOSize(GNSS_SERIAL_FIFO_SIZE);
      GNSS_SERIAL.begin(gnss_current_baudrate = 38400);
    }
  }

  for(int i = 0; i < MAX_LAST_NMEA;i++){
    last_nmea[i][0] = 0;
    last_nmea_time[i] = millis();
  }

  setupcounter++;
}

void gnss_setup() {
  gnss_setup_impl(setupcounter == 1);
}

static void clear_maxgs(MaxGs &g) { g = {0, 0, 0, 0, 0, 0, 0, -1.0f}; }

// 自機の分をリセットする（デモ／リプレイの切替時に呼ぶ。航跡の latlon_manager.reset() と同じ所）。
// 送信機の分は残す（デモ・リプレイの間はミラーしないので触られず、終われば続きから）。
void reset_maxgs() {
  clear_maxgs(maxgs_own);
}
// 受信した送信機の分だけリセットする（無線モードの切替時。自機の分は供給元が変わらないので残す）
void reset_maxgs_link() {
  clear_maxgs(maxgs_link);
}
// いま画面に出している方（ミラー中は送信機、それ以外は自機）
static const MaxGs &maxgs_shown() { return link_mirror_active() ? maxgs_link : maxgs_own; }

// 最大 G/S を更新する（NMEAパス・DEMOパス共通）。
// GNSS 時刻が有効な場合は JST 時刻を記録し、無効な場合は 0:00 として速度値だけ更新する。
// 5 分の最高速の窓の時計。★ リプレイ中は再生の時計（倍速・一時停止に合わせる。2026-11-14、BUG-108）。
//   ループ再生で 0 に戻ったときは差が大きくなり、5 分を越えたとして今の速度から数え直す。
static uint32_t maxgs_clock_ms() { return replaymode_gnssoff ? replay_virtual_ms : millis(); }

static void update_maxgs(MaxGs &g, float gs) {
  int jst_h = 0, jst_m = 0;
  // UBX モード・リプレイモード共に ubx_hour/ubx_min を参照（両モードとも更新済み）
  // （送信機の分も自機の時計で記録する。同じ時刻なので、記録した時刻として困らない）
  if (ubx_time_valid) {
    jst_h = (ubx_hour + 9) % 24;
    jst_m = ubx_min;
  }
  // 全時間最大 G/S
  if (gs > g.all) {
    g.all      = gs;
    g.all_hour = jst_h;
    g.all_min  = jst_m;
  }
  // 5 分保持最大 G/S
  if (gs > g.m5) {
    g.m5             = gs;
    g.m5_hour        = jst_h;
    g.m5_min         = jst_m;
    g.m5_last_update = maxgs_clock_ms();
  } else if (maxgs_clock_ms() - g.m5_last_update > 5UL * 60 * 1000) {
    // 5 分間更新がなければ現在の G/S にリセット
    g.m5             = gs;
    g.m5_hour        = jst_h;
    g.m5_min         = jst_m;
    g.m5_last_update = maxgs_clock_ms();
  }
}

// 最大 G/S の候補を 1 エポックぶん受け取る。ok = その速度を信じてよいか（供給元ごとに呼び出し側が決める）。
// ★ **トンネルの出入りで 237m/s のような値が出て、そのまま MAX G/S に残っていた**（実機）。
//   NAV-PVT の gSpeed は測位が切れたエポックでも値を持ち、受信不良の間は sAcc 2〜27m/s の
//   暴れ値になる（settings.h の GNSS_VSI_SACC_MAX_MPS / ESKF_SACC_MAX。ESKF は 248m/s を見ている）。
//   以前は stored_gs を無条件に入れていたので、1 エポックの化けが一日中残った。
// ★ さらに **2 エポック続けて ok だったときだけ、小さいほうを入れる。** 品質の申告が
//   正常なまま 1 エポックだけ跳ねる値も捨てるため。本物の最高速は 1 エポック（0.5 秒）では終わらない。
//   自機の分と送信機の分は別々に持つので、供給元が入れ替わって前の供給元の値と組になることは無い。
static void feed_maxgs(MaxGs &g, float gs, bool ok) {
  if (!ok) { g.prev_gs = -1.0f; return; }
  if (g.prev_gs >= 0.0f) update_maxgs(g, fminf(g.prev_gs, gs));
  g.prev_gs = gs;
}

extern unsigned long last_gnss_time;  // 実体は下方で定義（apply_replay_row から先に参照するため）

// リプレイ: CSV 1行分の内容を GNSS の内部状態に反映する。
// 通常モードで handle_navpvt() が UBX-NAV-PVT から行っていることと同じ内容を CSV から行う。
// CSV に列が無い項目（v5 データの高度など）は更新せず、直前の値／実センサ値のままにする。
// 姿勢ログ由来の値。実センサーではないので attitude_* とは別に保持する。
static float    replay_roll_deg  = 0.0f;
static float    replay_pitch_deg = 0.0f;
static float    replay_yaw_deg   = 0.0f;
static float    replay_pitch_avg = 0.0f;
static float    replay_alpha_avg = 0.0f;
static float    replay_roll_trim = 0.0f;
static float    replay_yaw_acc95 = 0.0f;
static float    replay_wind_mps  = 0.0f;
static float    replay_wind_dir  = 0.0f;
static uint16_t replay_att_have  = 0;   // RHAVE_ATT* のビット
// 推定 IAS* と、大きい枠に何を出していたか（飛行 CSV の tas_mps / hdr 列。tas.h の TasHdr）。
// ★ 記録された値をそのまま出す。いまの V0・K で計算し直さない（docs/pons_tas.md §6）。
static float    replay_tas       = 0.0f;
static bool     replay_tas_have  = false;
static int8_t   replay_hdr       = -1;    // -1 = hdr 列が無い（古い CSV）

// リプレイ中のロール・ピッチ。姿勢ログが無い日は false（表示しない）。
bool get_replay_attitude(float &roll, float &pitch) {
  if (!(replay_att_have & RHAVE_ATT)) return false;
  roll  = replay_roll_deg;
  pitch = replay_pitch_deg;
  return true;
}

// 以下はその列が CSV にあり、値が入っている行だけ true（姿勢の列の無い古い CSV では出さない）。
bool get_replay_pitch_avg(float &avg) {
  if (!(replay_att_have & RHAVE_ATT_AVG)) return false;
  avg = replay_pitch_avg;
  return true;
}
bool get_replay_alpha_avg(float &avg) {
  if (!(replay_att_have & RHAVE_ALPHA)) return false;
  avg = replay_alpha_avg;
  return true;
}
bool get_replay_roll_trim(float &trim) {
  if (!(replay_att_have & RHAVE_ATT_TRIM)) return false;
  trim = replay_roll_trim;
  return true;
}
bool get_replay_wind(float &speed_mps, float &dir_to_deg) {
  if (!(replay_att_have & RHAVE_ATT_WIND)) return false;
  speed_mps  = replay_wind_mps;
  dir_to_deg = replay_wind_dir;
  return true;
}
bool get_replay_tas(float &mps) {
  if (!replay_tas_have) return false;
  mps = replay_tas;
  return true;
}
bool get_replay_hdr(int &hdr) {
  if (replay_hdr < 0) return false;
  hdr = replay_hdr;
  return true;
}
bool get_replay_yaw(float &yaw, float &acc95) {
  if (!(replay_att_have & RHAVE_ATT_YAW)) return false;
  yaw   = replay_yaw_deg;
  acc95 = replay_yaw_acc95;
  return true;
}

static void apply_replay_row(const ReplayRow* row) {
  last_gnss_time = millis();

  // --- 姿勢（姿勢ログがある日のみ）---
  if (row->have & RHAVE_ATT) {
    replay_roll_deg  = row->roll;
    replay_pitch_deg = row->pitch;
    replay_yaw_deg   = row->yaw;
    replay_pitch_avg = row->pitch_avg;
    replay_alpha_avg = row->alpha_avg;
    replay_roll_trim = row->roll_trim;
    replay_yaw_acc95 = row->yaw_acc95;
    replay_wind_mps  = row->wind_mps;
    replay_wind_dir  = row->wind_dir;
    replay_att_have  = row->have & (RHAVE_ATT | RHAVE_ATT_YAW | RHAVE_ATT_AVG |
                                    RHAVE_ATT_TRIM | RHAVE_ATT_WIND | RHAVE_ALPHA);
  } else {
    // ★ 姿勢が空欄の行（ESKF が未収束・止まっていた区間）では消す（2026-11-14、BUG-106）。残すと直前の姿勢と風が固まって出る
    replay_att_have = 0;
  }
  // 推定 IAS* と大きい枠の中身は姿勢の有無と別に毎行（姿勢が無い区間は hdr = 0 = 真方位で記録されている）
  replay_tas      = row->tas;
  replay_tas_have = (row->have & RHAVE_TAS) != 0;
  replay_hdr      = row->hdr;

  // --- 位置 ---
  if (stored_latitude != row->lat || stored_longitude != row->lon)
    if (!is_demo_active()) new_location_arrived = true;
  stored_latitude  = row->lat;
  stored_longitude = row->lon;
  ubx_pos_valid    = true;
  stored_fixtype   = 2;

  // --- 対地速度・真方位・高度 ---
  if (row->have & RHAVE_GNSSALT)
    stored_gnss_altitude = row->gnss_altitude;
  if (row->have & RHAVE_GS) {
    stored_gs = row->gs;
    // CSV には測位の品質（fixOK・sAcc）の列が無いので、1 エポックだけの跳ねを捨てるだけ（feed_maxgs）
    feed_maxgs(maxgs_own, stored_gs, true);
  }
  if (row->have & RHAVE_TTRACK) {
    if (!is_demo_active()) newcourse_arrived = true;
    replay_course_t_ms = row->t_ms;
    stored_truetrack = row->ttrack;
    if (stored_truetrack < 0 || stored_truetrack > 360)
      stored_truetrack = 0;
  }
  if (row->have & RHAVE_NUMSAT)
    stored_numsats = row->numsat;

  // --- 日時 ---
  // CSV は JST で記録されているが ubx_* は UTC 前提で扱われるので UTC に戻す。
  int y = row->year, mo = row->month, d = row->day, h = row->hour;
  if (row->have & RHAVE_DATE) {
    jstToUtc(&y, &mo, &d, &h);
    ubx_year  = y;
    ubx_month = mo;
    ubx_day   = d;
    ubx_date_valid = true;
  } else {
    h = (h + 24 - 9) % 24;  // 日付列が無い場合は時刻だけ 9 時間戻す
  }
  ubx_hour = h;
  ubx_min  = row->minute;
  ubx_sec  = row->second;
  ubx_cs   = row->centisecond;
  ubx_time_valid = true;
  gnss_fix_millis = millis();

  // imu / airdata のセンサ値オーバーライド用に最後の行を保持する
  replay_last_row   = *row;
  replay_last_valid = true;

  // リプレイ中は CSV 保存されないが、航跡の記録（add_latlon_track）はここで行われる
  try_enque_savecsv();

  // 初回のみ再生開始時刻を SD ログに残す
  if (!s_replay_time_logged && (row->have & RHAVE_DATE)) {
    s_replay_time_logged = true;
    enqueueTask(createLogSdfTask("GNSS TIME(REPLAY): %04d-%02d-%02d %02d:%02d:%02d JST",
      row->year, row->month, row->day, row->hour, row->minute, row->second));
  }
}

// ---- デモ飛行の地点定義 ----
// lat/lon はその地点のおおよその中心。basetrack は基準となる進行方位で、
// 海岸線や川筋に沿って飛んでいるように見える向きを選んである。
struct demo_site_def {
  const char* name;
  double lat;
  double lon;
  int basetrack;
};
static const demo_site_def DEMO_SITES[DEMO_SITE_COUNT] = {
  { "OFF",       0,             0,             0   },
  { "BIWAKO",    PLA_LAT,       PLA_LON,       280 },
  { "SHIRAHAMA", SHIRAHAMA_LAT, SHIRAHAMA_LON, 200 },
  { "KASAOKA",   KASAOKA_LAT,   KASAOKA_LON,   250 },
  { "FUJIGAWA",  FUJIGAWA_LAT,  FUJIGAWA_LON,  190 },
  { "TOKYO",     SHINURA_LAT,   SHINURA_LON,   220 },
  { "OSAKA",     OSAKA_LAT,     OSAKA_LON,     240 },
};

demo_site_t get_demo_site() {
  return demo_site;
}

const char* get_demo_site_name(demo_site_t site) {
  if (site >= DEMO_SITE_COUNT) return "?";
  return DEMO_SITES[site].name;
}

bool is_demo_active() {
  return demo_site != DEMO_OFF;
}

// 地点を切り替える。仮想機体をその地点の中心に置き直し、軌跡も消す
// （前の地点の軌跡が地球の反対側に残っていると描画が破綻するため）。
// 意図して直さない（2026-11-14 の監査）: デモの境目（15km の戻し・360° の折り返し・速度の戻し）は見送り（練習用で困っていない）
void set_demo_site(demo_site_t site) {
  if (site >= DEMO_SITE_COUNT) site = DEMO_OFF;
  const bool was_demo = (demo_site != DEMO_OFF);
  demo_site = site;
  if (site != DEMO_OFF) {
    demo_lat = DEMO_SITES[site].lat;
    demo_lon = DEMO_SITES[site].lon;
    demo_truetrack = DEMO_SITES[site].basetrack;
  }
  latlon_manager.reset();
  reset_maxgs();  // モード切替時に最大 G/S をリセット
  // AUTO10K の折返しフェーズ。デモ中は仮想機体の位置で動くので、抜けるときに
  // 実飛行の値へ戻す（リプレイと同じ理由。apply_auto10k_status() のコメント参照）。
  // 地点から地点へ移るときは戻さない ― デモはそのまま続いているため。
  if (was_demo && site == DEMO_OFF) auto10k_restore_flight_phase();
}

void set_demo_off() {
  set_demo_site(DEMO_OFF);
}

unsigned long last_latlon_manager = 0;
static unsigned long last_latlon_manager_link = 0;   // 送信機の航跡（latlon_manager_link）の最後の点の時刻
unsigned long last_gnss_save_time = 0;
unsigned long last_gnss_time = 0;// last position update time.


// ubx_* 変数（UBX NAV-PVT 解析結果 or リプレイモードでミラーされた値）から GnssDate を返す
GnssDate get_gnss_date(){
  GnssDate d;
  d._year  = ubx_year;
  d._month = ubx_month;
  d._day   = ubx_day;
  d._valid = ubx_date_valid;
  return d;
}
// ubx_* 変数から GnssTime を返す
GnssTime get_gnss_time(){
  GnssTime t;
  t._hour  = ubx_hour;
  t._min   = ubx_min;
  t._sec   = ubx_sec;
  t._cs    = ubx_cs;
  t._valid = ubx_time_valid;
  return t;
}

// GNSS の UTC 日時から、JST の日付を YYYYMMDD の整数で返す。0 = 時刻がまだ無い。
// 「前回の較正から日付をまたいだか」の判定に使う。
//
// ★ UTC の日付では使えない。夜明けの飛行（05:00 JST）は 前日 20:00 UTC なので、
//   前日夕方に較正したときと UTC 日付が一致してしまい、
//   「前日に組み立てて較正 → 翌朝飛ぶ」という一番ありそうな経路を取りこぼす。
uint32_t get_gnss_jst_yyyymmdd() {
  GnssDate d = get_gnss_date();
  GnssTime t = get_gnss_time();
  if (!d.isValid() || !t.isValid()) return 0;
  int y = d.year(), mo = d.month(), da = d.day(), h = t.hour();
  utcToJst(&y, &mo, &da, &h);
  return (uint32_t)y * 10000UL + (uint32_t)mo * 100UL + (uint32_t)da;
}

// GNSS の UTC 時刻から、JST の時刻を HHMM の整数で返す。-1 = 時刻がまだ無い。
// APPLY した時刻を設定画面に出すため（2026-11-27〜）。日付と同じ測位から取るので、上の get_gnss_jst_yyyymmdd() と続けて呼べば
// 日付と食い違わない（ubx_* を書き換えるのも同じ Core0 の loop() なので、2 つの呼び出しの間に変わらない）。
int get_gnss_jst_hhmm() {
  GnssDate d = get_gnss_date();
  GnssTime t = get_gnss_time();
  if (!d.isValid() || !t.isValid()) return -1;
  int y = d.year(), mo = d.month(), da = d.day(), h = t.hour();
  utcToJst(&y, &mo, &da, &h);
  return h * 100 + t.minute();
}

unsigned long last_demo_gnss_update = 0;

// 飛行軌跡（トラックログ）に現在位置を追加する。
// 追加間隔を速度に応じて調整することで、約 50m おきに記録する。
//   低速（停止近く）→ 最大 15 秒間隔（静止中に大量の点が積まれるのを防ぐ）
//   高速（約 20m/s）→ 最小 1 秒間隔
// ★ **航跡も自機の分（latlon_manager）と受信した送信機の分（latlon_manager_link）を別々に持つ**（2026-11-23〜、ユーザー）。
//   地図にはいま出している方だけを描く（gnss_track_shown()。ミラー中は送信機、それ以外は自機）。以前は 1 本で、
//   受信が切れている（NO SIGNAL）間だけボートの位置が足され、受信が戻ると機体の点とつながって嘘の線になっていた。
// ★ 点の間隔はその航跡の持ち主の速度で決める（mps）。ボートの速度で機体の航跡を間引くと、止まっているボートでは
//   飛んでいる機体の航跡がいつも 15 秒おきになる。
static void add_track_point(LatLonManager &m, unsigned long &last_ms, float lat, float lon, double mps) {
  int tracklog_interval = constrain(50000/(1.0+mps/2.0), 1000, 15000);//約50mおきに一回記録するような計算となる。
  if(is_demo_active()){
    tracklog_interval = 900;  // デモモードは短めの間隔でアニメーション的に記録
  }
  // ★ リプレイの早送り中は、間隔を倍率で割って**点の間隔を実時間のときと同じ約 50m に保つ**。
  //   間隔は実時間（millis）で数えているので、x20 だと点が 20 倍離れる。航跡の描画は
  //   TRACK_BREAK_M（300m）以上離れた点の間に線を引かないので、割らないと早送りの航跡が
  //   ほとんど切れてしまう。
  if(getReplayMode()){
    tracklog_interval /= get_replay_speed();
  }
  if(millis() - last_ms > tracklog_interval){
    m.addCoord({ lat, lon});
    last_ms = millis();
  }
}

// 自機の航跡（デモ・リプレイの位置もこちら）。速度は自機の速度（デモ中はデモの速度、リプレイ中は CSV の速度）。
void add_latlon_track(float lat,float lon){
  add_track_point(latlon_manager, last_latlon_manager, lat, lon, is_demo_active() ? demo_mps : stored_gs);
}
// 受信した送信機の航跡。速度は送信機の速度。
static void add_latlon_track_link(float lat, float lon, double mps) {
  add_track_point(latlon_manager_link, last_latlon_manager_link, lat, lon, mps);
}
// 送信機の航跡を捨てる（無線モードの切替時。reset_maxgs_link() と同じ）
void reset_track_link() {
  latlon_manager_link.reset();
}
// 地図に描く航跡（ミラー中は送信機の分、それ以外は自機の分）
LatLonManager &gnss_track_shown() {
  return link_mirror_active() ? latlon_manager_link : latlon_manager;
}

bool gnss_new_location_arrived(){
  if(is_demo_active()){
    // 実 GNSS と同じく 2Hz (500ms 間隔) で仮想位置を更新する。
    // 位置変位は 1Hz 時の半分 (0.00005 → 0.000025) にすることで、
    // 1 秒あたりの移動距離を同じに保つ。
    // millis() は約 49.7 日で 0 に戻る。右辺で足すとその瞬間に閾値が壊れるので、
    // 必ず「引き算して比べる」形にする（引き算なら符号なし演算で差が保たれる）。
    if(millis() - last_demo_gnss_update >= 500){
      const demo_site_def& site = DEMO_SITES[demo_site];
      int demo_spd = 10;
      demo_lat += 0.000025*demo_spd*cos(radians(get_gnss_truetrack()));
      // 選択中の地点から離れすぎたら中心に戻す（地図の収録範囲から出ないように）
      if(calculateDistanceKm(demo_lat,demo_lon,site.lat,site.lon) > 15){
        demo_lat = site.lat;
        demo_lon = site.lon;
        latlon_manager.reset();
      }
      demo_lon += 0.000025*demo_spd*sin(radians(get_gnss_truetrack()));
      last_demo_gnss_update = millis();
      new_location_arrived = true;
      demo_mps = 7 + sin(millis() / 1500.0);
      update_maxgs(maxgs_own, demo_mps);  // DEMOモードでも最大 G/S を更新（自機の分。デモ中はミラーしない）
      
      
      int basetrack = site.basetrack;
      if(demo_site == DEMO_BIWAKO && destination_mode == DMODE_AUTO10K && auto10k_status == AUTO10K_INTO)
        basetrack = 100;  // 琵琶湖の折り返し後は東向き

      
      int target_angle = basetrack+(20 + 10*sin(millis() / 2100.0)) * sin(millis() / 3000.0)+50*sin(millis() / 10000.0);

      int demo_steer_angle = target_angle - demo_truetrack;
      if(demo_steer_angle < -180){
        demo_steer_angle += 360;
      }else if(demo_steer_angle > 180){
        demo_steer_angle -= 360;
      }
      // 2Hz 化により呼び出し頻度が 2 倍になったため、1 呼び出しあたりの旋回ゲインを半分 (0.2 → 0.1) にして旋回速度を同等に保つ。
      demo_truetrack += demo_steer_angle*0.1*(max(0,sin(millis() / 5000.0)));//basetrack + (10 + 5*sin(millis() / 2100.0)) * sin(millis() / 3000.0)+50*sin(millis() / 10000.0);
      if(demo_truetrack > 360)
        demo_truetrack -= 360;
      else if(demo_truetrack < 0)
        demo_truetrack += 360;

      newcourse_arrived = true;
      add_latlon_track(demo_lat, demo_lon);
    }
  }

  // ★★ **ミラー中は「電波が届いた」ことが新しい位置の合図。**
  //   値は accessor が機体のものに差し替えるが、**刻みは自機の GNSS が作っていた**
  //   ため、受信機の GNSS が不調だと（fix 未確定／NAV-PVT が来ない）ナビの判定が
  //   丸ごと止まっていた: Auto10km の INTO/AWAY、`100km 以上離れています`、
  //   ステア角と旋回指示、旋回角速度・旋回音・コース逸脱警報、緑の航跡。
  //   **地図は 1050ms の強制再描画で出続けるので、止まっていることに気づけない。**
  //   受信モードは「CSV の代わりに電波からリプレイする」実装なので、
  //   apply_replay_row() と同じくここで刻みを作るのが筋。
  //   ★ 送信機の航跡をここで足すのは try_enque_savecsv() が自機の ubx_* 待ちだから
  //     （あちらはボート自身の CSV を書く役で、自機の航跡を足す。2026-11-23〜 航跡は 2 本）。
  //   ★ 位置を進めるのは**送信機が fix しているフレームだけ**（自機の NAV-PVT で
  //     ubx_pos_valid を見るのと同じ）。起動してまだ一度も fix していない送信機は
  //     (0, 0) を送ってくるので、通すと Auto10km が「10km 以上離れた」と復路へ切り替えて
  //     SD に保存し、「100km 以上離れています」も鳴り、航跡に (0, 0) が積まれる。
  //     方位の刻み（newcourse_arrived）は自機と同じく fix と無関係に立てる。
  if (link_mirror_active() && link_take_new_frame()) {
    if (link_get_fix_ok()) {
      new_location_arrived = true;
      add_latlon_track_link(get_gnss_lat(), get_gnss_lon(), get_gnss_mps());   // 送信機の航跡（自機の航跡とは別）
    }
    newcourse_arrived    = true;
    // MAX G/S も送信機の分へ（自機の分は下の UBX 経路）。sAcc は電波に載っていないので、
    // 機体の gnssFixOK と GNSS の断線（LINK_ST_GNSS_LOST）で判断する。
    feed_maxgs(maxgs_link, (float)get_gnss_mps(),
               link_get_fix_ok() && !(link_sender_status() & LINK_ST_GNSS_LOST));
  }
  return new_location_arrived;
}

void set_new_location_off(){
  new_location_arrived = false;
}



bool getReplayMode(){
  return replaymode_gnssoff;
}

// 方位（newcourse_arrived）を測った時刻 [ms]。旋回角速度（.ino の update_degpersecond）の窓の時刻。
// ★ リプレイ中は CSV の行の時刻を返す。millis() は実時間なので、x2 / x20 では同じ方位の変化を
//   1/2・1/20 の時間で割って deg/s が 2 倍・20 倍に出ていた（表示も旋回音も。2026-11-11 まで）。
//   再生の倍率・一時停止・PLAY FLIGHT ONLY の飛ばしは t_ms に織り込み済み。
//   ファイルの末尾から先頭へ戻ると値が小さくなる（窓の側で捨てる）。
// それ以外（実 GNSS・ミラー・デモ）は受け取った時刻 millis()。
uint32_t get_gnss_course_ms(){
  if (replaymode_gnssoff) return replay_course_t_ms;
  return millis();
}

// リプレイを抜けた時刻（gnss_ubx_watchdog の UBX の途絶を、ここから数える。BUG-67）。0 = 抜けていない
static uint32_t s_replay_exit_ms = 0;
void set_replaymode(bool replaymode){
  const bool was_replay = replaymode_gnssoff;
  // ★ 別のファイルへ切り替えたとき（was_replay のまま true）も、開始時刻のログを出し直す（BUG-105）
  if (replaymode) s_replay_time_logged = false;
  // ★ 新しいファイルを Core1 が開くまで、前のファイルの行を使わない（gnss_loop のリプレイの分岐。BUG-105）
  if (replaymode) {
    s_replay_wait_seq  = replay_init_seq;
    s_replay_wait_init = true;
  }
  replaymode_gnssoff = replaymode;
  // ★ 再生を始めるときに必ず落とす。Core1 の init_replay() も先頭で落とすが、
  //   あちらは非同期なので、Core0 が先に前回の true を読んで
  //   **正常なファイルの再生をいきなり解除してしまう**競合が起きる。
  if (replaymode) replay_file_bad = REPLAY_BAD_NONE;
  reset_maxgs();  // モード切替時に最大 G/S をリセット
  // AUTO10K の折返しフェーズ。再生中は再生データで動くので、抜けるときに
  // 実飛行の値へ戻す（再生した過去フライトのフェーズを持ち込まないため）。
  if (was_replay && !replaymode) auto10k_restore_flight_phase();
  // 別ファイルに切り替えた直後に、前のファイルの高度/上昇率/気圧を
  // 一瞬だけ表示してしまわないようにクリアする
  replay_last_valid = false;
  replay_att_have   = 0;      // 前のファイルの姿勢を残さない
  replay_tas_have   = false;
  replay_hdr        = -1;

  // ★重要: 再生で書き込まれた「過去の日時」を捨てる。
  // apply_replay_row() は CSV の日時を ubx_* にそのまま入れるため、リプレイを
  // 抜けた直後は日付が再生した飛行の日のままになる。屋内など GNSS フィックスが
  // 無い場所ではこれが更新されないので、get_jst_now() が過去の日付を返し続け、
  // 各種ログ（imuraw / 飛行CSV。当時は imu_replaydata も）が「その日のファイル」へ
  // 机の上の値を追記してしまう。実際に imu_replaydata/20260726.txt が
  // 実機で生成され、2026 大会のリプレイ再現を壊した。
  // 本物の NAV-PVT が届くまで日時は無効とする。
  ubx_date_valid = false;
  ubx_time_valid = false;
  ubx_pvt_valid  = false;
  ubx_gnssFixOK  = false;   // 書き込み側の保険（get_gnss_fixok()）も一緒に落とす
  // 位置と速度も同じ。apply_replay_row() が fix あり・CSV の速度を入れているので、
  // 抜けたら本物の NAV-PVT が来るまで「fix なし・止まっている」にしておく。
  // GNSS が生きていれば 0.5 秒で上書きされるが、黙っている GNSS だと
  // 再生した飛行の fix と速度が残り、update_moving()（power.cpp）が「動いている」と見続ける。
  // 意図して直さない（2026-11-14 の監査）: ファイルの切り替え（true→true）では stored_* と ubx_state を戻さない。欠けた列は再生前の値のまま（最初から再生したときと同じ扱い）
  if (was_replay && !replaymode) {
    ubx_pos_valid  = false;
    stored_fixtype = 0;
    stored_gs      = 0;
    stored_numsats = 0;      // 再生した衛星数を残さない（GNSS が生きていれば次の NAV-PVT で入る）
    // ★ リプレイ中も GNSS のバイトは読み捨てて「届いている」と記録するが、UBX の受信時刻（last_nmea_time）は
    //   古いまま。抜けた直後に見張りが「バイトは来るのに UBX が 10 秒来ない」と誤って判断し、設定を一式
    //   送り直していた（時刻を入れた回数なども消える）。UBX の途絶は抜けた時刻から数える（BUG-67）。
    const uint32_t t = millis();
    s_replay_exit_ms = t ? t : 1;
  }
}
// GNSS モジュールからの Serial データを受信・解析するメインループ処理。
// 描画の途中でも複数回呼ばれることで、GNSS データの取りこぼしを防ぐ（id は呼び出し箇所識別子）。
//
// 異常検知（gnss_ubx_watchdog）:
//   - バイトは届くのに UBX が GNSS_UBX_LOST_RECONFIG_MS 来ない → 設定を一式送り直す（GNSS がリセットした）
//   - 30 秒間バイトも UBX も届かない → gnss_setup() でボーレートを替えて掴み直す
//   - リプレイモードで非 ASCII 文字が 10 回連続 → gnss_setup()
//   - FIFO バッファが 256 を超えている → 警告ログを出す
// UBX の見張り（gnss_loop の頭で呼ぶ）。
// ★ バイトは届いているのに UBX が来ない＝GNSS は生きているが設定を失った。電源の瞬断などで GNSS だけが
//   リセットすると工場出荷の設定（NMEA だけで UBX は出さない）に戻る。ボーレートを替えるだけの再試行では
//   戻らず、こちらは NMEA を読まないので、**本体を再起動するまで位置が二度と戻らなかった**
//   （2026-11-04、焼損した主基板の機体で GNSS が 2 回リセットして判明。debug/v7-noise-test の docs/noise_test.md）。
//   そのときは設定を一式送り直す。
// ★ バイトも来ないとき（コネクタが抜けた・GNSS に電源が無い）は今までどおりボーレートだけを替える。
//   設定を送ると ACK 待ちの空振りで Core0 が約 5 秒止まるため。
// ★ 送り直しても戻らないときは間隔を倍にしていく（30 → 60 → 120 → 240 秒）。壊れた GNSS がゴミを出し続けると、
//   30 秒ごとに数秒ずつ止まることになるため。
static uint8_t  s_reconfig_count  = 0;   // 設定を送り直した回数（起動から）
static uint8_t  s_reconfig_streak = 0;   // 続けて送り直した回数（UBX が戻ったら 0）
static uint32_t s_reconfig_ms     = 0;   // 最後に送り直した時刻（0 = 戻るのを待っていない）
static uint32_t s_reconfig_frames = 0;   // 送り直したときの ubx_frames
static void gnss_ubx_watchdog() {
  const uint32_t now = millis();
  if (s_reconfig_ms != 0 && ubx_frames != s_reconfig_frames) {   // 送り直したあと UBX が戻った
    enqueueTask(createLogSdfTask("GNSS RECONFIG #%u: UBX back %lus after resend",
                                 (unsigned)s_reconfig_count, (unsigned long)((now - s_reconfig_ms) / 1000)));
    s_reconfig_ms     = 0;
    s_reconfig_streak = 0;
  }
  if (GNSS_SERIAL.available() != 0) return;
  const uint32_t guard = 30000UL << (s_reconfig_streak < 3 ? s_reconfig_streak : 3);
  if (now - last_gnss_setup_time <= guard) return;
  // UBX の途絶は、最後の UBX と、リプレイを抜けた時刻（BUG-67）の新しいほうから数える
  uint32_t last_ubx = get_gnss_nmea_time(0);
  if (s_replay_exit_ms != 0 && (int32_t)(s_replay_exit_ms - last_ubx) > 0) last_ubx = s_replay_exit_ms;
  const uint32_t ubx_age     = now - last_ubx;
  const bool     bytes_alive = (now - gnss_last_byte_ms) < GNSS_CONN_TIMEOUT_MS;
  if (ubx_age > GNSS_UBX_LOST_RECONFIG_MS && bytes_alive) {
    if (s_reconfig_count  < 255) s_reconfig_count++;
    if (s_reconfig_streak < 255) s_reconfig_streak++;
    enqueueTask(createLogSdfTask("GNSS RECONFIG #%u: no UBX for %lus but bytes arriving (GNSS reset?) -> resend config",
                                 (unsigned)s_reconfig_count, (unsigned long)(ubx_age / 1000)));
    gnss_setup_impl(true);
    gnss_sig_restart();   // GNSS は工場出荷に戻っているので、衛星系の設定も読み直して入れ直す
    s_reconfig_ms     = millis();
    s_reconfig_frames = ubx_frames;
  } else if (ubx_age > 30000) {
    DEBUGW_PLN(20250923,"Lost UBX frame for 30 seconds. resetup.");
    gnss_setup();   // バイトも来ない: ボーレートだけを替える
  }
}

// 起動時の CFG-ANA-USE_ANA（2026-11-13〜。s_ana_mode のコメント）。gnss_setup_impl の ⑦ は起動時には送らないので、
// 最初の NAV-PVT（handle_navpvt が s_rtc_boot_checked を立てる）のあとにここで 1 回だけ送る。
//   BT1 が生きていた → 「有効」（RAM と BBR）。
//   BT1 が切れていた（コールドスタート）→ 「無効」（RAM と BBR）。この起動の間は予測を作らないので、BBR に「無効」が残って
//     次の起動で「有効」になるのが最初の NAV-PVT のあと（約 1 秒）まで遅れても、失う予測は無い。
// 結果は log.txt の `GNSS ANA on/off for this boot ...: ack`（ACK は process_ubx が受ける）。
static void gnss_ana_boot_tick() {
  if (s_ana_ack_wait_ms != 0 && millis() - s_ana_ack_wait_ms > 2000) {
    s_ana_ack_wait_ms = 0;
    ana_boot_log("no answer");
  }
  if (s_ana_mode != ANA_MODE_UNDECIDED || !s_rtc_boot_checked) return;
  if (!gnss_signal_cfg_settled()) return;   // BeiDou・QZSS の有効化（gnss_sig_tick）が先。同じ VALSET の ACK を取り違えないため
  if (replaymode_gnssoff) return;   // リプレイ中は GNSS の返事を読み捨てている。抜けてから送る
  if (!GNSS_USE_ANA) { s_ana_mode = ANA_MODE_OFF_SETTING; return; }   // ⑦ が「無効」を送り済み
  s_ana_mode = (s_rtc_alive_on_boot || !GNSS_ANA_OFF_ON_COLD) ? ANA_MODE_ON : ANA_MODE_OFF_COLD;
  ana_send_valset(s_ana_mode == ANA_MODE_ON);
  const uint32_t t = millis();
  s_ana_ack_wait_ms = t ? t : 1;
}

// 起動時の CFG-SIGNAL の読み書き（上の GNSS_SIG_KEYS のコメントの ①〜③）。1 つ送っては返事を待つ。
// GNSS が UBX を出し始めたら（＝ gnss_setup の設定とボーレートが通ったら）始める。最初の NAV-PVT は待たない。
static void gnss_sig_tick() {
  if (s_sig_phase >= SIG_DONE) return;
  if (replaymode_gnssoff) return;   // リプレイ中は GNSS の返事を読み捨てている。抜けてから読む
  if (s_sig_wait_ms != 0) {
    if (millis() - s_sig_wait_ms > GNSS_SIG_TIMEOUT_MS) {
      if (s_sig_phase == SIG_ENABLE) gnss_sig_enable_log("no answer");
      else enqueueTask(createLogSdfTask("GNSS SIGNAL %s: no answer", gnss_sig_layer_name()));
      gnss_sig_advance();
    }
    return;
  }
  // ★ 読み直しを始めてから UBX が来るのを待つ（2026-11-14、BUG-99）。以前は起動からの累計を見ていて、設定の送り直しの
  //   直後（GNSS は工場出荷に戻って UBX を出していない）でも素通りし、返事の無い問い合わせ 3 回で SIG_DONE に入って、
  //   そのあと UBX が戻っても衛星系の設定を入れ直さなかった
  if (ubx_frames == s_sig_frames0) return;
  if (s_sig_phase == SIG_ENABLE) gnss_sig_send_enable();
  else                           gnss_sig_send_get();
}

void gnss_loop(int id) {

  // UBX が途絶えたら GNSS を掴み直す・設定を送り直す（gnss_ubx_watchdog）。
  // リプレイ中は実 GNSS のデータを読み捨てており last_nmea_time が更新されないため、
  // この見張りが 30 秒ごとに誤発火してしまう。gnss_setup() は合計数百 ms の
  // 待ちを含み Core0 を止めるので、リプレイ中は無効にする。
  // （リプレイを抜けた直後は last_nmea_time が古いままだが、見張りは抜けた時刻から数える。BUG-67）
  if (!replaymode_gnssoff) gnss_ubx_watchdog();
  const int rx_backlog = GNSS_SERIAL.available();
  if (rx_backlog > s_rx_backlog_peak) s_rx_backlog_peak = rx_backlog;
  if(rx_backlog > 256){
    DEBUGW_P(20250923,"ID=");
    DEBUGW_P(20250923,id);
    DEBUGW_P(20250923," Caution, remaining FIFO buffer. avail=");
    DEBUGW_PLN(20250923,GNSS_SERIAL.available());
  }

  #ifdef DEBUG_GBX_NMEA
  // 起動後最初の 64 バイトを Hex ダンプ（モジュールが何を出力しているか確認用）
  static int ubx_raw_dump_remain = 64;
  if (ubx_raw_dump_remain > 0 && GNSS_SERIAL.available() > 0) {
    Serial.print("[UBX] raw(first64): ");
  }
  #endif

  while (GNSS_SERIAL.available() > 0) {
    uint8_t c = GNSS_SERIAL.read();
    if(GNSS_SERIAL.overflow()){
      gnss_rx_ovf++;
      DEBUGW_P(20250923,"!!WARNING!! GNSS FIFO Overflow avail=");
      DEBUGW_PLN(20250923,GNSS_SERIAL.available());
      enqueueTask(createLogSdTask("!!ERROR!! GNSS FIFO overflow"));
      userled_forced_on = true;
    }
    if (!replaymode_gnssoff) {
      // UBX バイナリモード: 全バイト値が有効なので ASCII チェック不要
      #ifdef DEBUG_GBX_NMEA
      // 起動後最初の 64 バイトを Hex ダンプ（NMEA混在 or UBX? の確認）
      if (ubx_raw_dump_remain > 0) {
        Serial.print(c, HEX); Serial.print(" ");
        ubx_raw_dump_remain--;
        if (ubx_raw_dump_remain == 0) Serial.println("\n[UBX] raw dump done");
      }
      #endif
      gnss_connection = true;
      gnss_last_byte_ms = millis();
      process_ubx(c);  // UBX バイナリパーサーに渡す
    } else {
      // リプレイモードでは実 GNSS シリアルデータを単純に読み捨てる。
      // （旧実装は c>=128 で gnss_setup() を呼んでいたが、UBX バイナリでは
      //   128 以上のバイトが常に流れるため GNSS 再初期化を繰り返してしまっていた）
      (void)c;
      gnss_connection = true;
      gnss_last_byte_ms = millis();
    }
  }

  // 起動時の ANA の有効・無効（BT1 の生死が分かってから 1 回だけ送る）。航法データベースを戻し始めるより先に送る。
  gnss_ana_boot_tick();
  // 起動時に衛星系の設定（CFG-SIGNAL）を読んで log.txt に残し、BeiDou・QZSS が切られていれば入れる
  gnss_sig_tick();

  // 航法データベース（SD に置いて BT1 が切れていた起動で戻す）の見回り。送るのも少しずつで待たない。
  // リプレイ中は中で打ち切って戻る（返事を読み捨てているため）。
  gnss_dbd_tick();

  // ============================================================
  // リプレイモード: SD の飛行 CSV を再生する
  //
  // Core1 (load_replay) が CSV を1行ずつパースして replay_rows[] に積み、
  // ここでは「再生経過時間に達した行」を取り出して stored_* / ubx_* に反映する。
  // ペーシングを Core0 側で行うため、SD の応答待ちに再生速度が引きずられない。
  // ============================================================
  if (replaymode_gnssoff) {
    static unsigned long last_replay_request = 0;

    // ★ リプレイを続けられない。ここで解除しないと、下の「末尾ならループ再生」が
    //   延々と init を繰り返し、地図が固まったまま SD を叩き続ける。
    //   通常の GNSS に戻して音で知らせ、理由をログに残す（対処が違うため）。
    if (replay_file_bad != REPLAY_BAD_NONE) {
      const uint8_t reason = replay_file_bad;
      replay_file_bad = REPLAY_BAD_NONE;
      set_replaymode(false);
      set_replay_filename("");
      // 最低保証音量は付けない。設定画面で操作した直後に鳴るので持ち主はその場にいる
      // （60 は「離れていても電池切れに気づける」ための仕組みで、電池警告専用）。
      enqueueTask(createPlayMultiToneTask(330, 200, 2, 3));
      enqueueTask(createLogSdTask(reason == REPLAY_BAD_NOSD
                                  ? "REPLAY canceled: SD not available"
                                  : "REPLAY canceled: file is not a flight log"));
      return;
    }

    // ★ ファイルを選び直した直後は、Core1 が新しいファイルを開く（init_replay）まで何も反映しない（2026-11-14、BUG-105）。
    //   それまでのリングバッファと EOF は前のファイルのもので、消したばかりの航跡・最高速に前のファイルの行が入っていた
    if (s_replay_wait_init) {
      if (replay_init_seq == s_replay_wait_seq) return;
      s_replay_wait_init = false;
    }

    // --- 再生時計の更新 ---
    uint32_t now = millis();
    if (replay_seen_seq != replay_init_seq) {
      // Core1 が init_replay() を実行した → 先頭から再生し直す
      replay_seen_seq   = replay_init_seq;
      replay_virtual_ms = 0;
      replay_last_tick  = now;
      s_replay_rows_pass = 0;
    }
    if (replay_paused) {
      replay_last_tick = now;   // 停止中は経過を積まない（再開時に飛ばないように基準だけ進める）
    } else {
      replay_virtual_ms += (now - replay_last_tick) * (uint32_t)get_replay_speed();
      replay_last_tick   = now;
    }
    uint32_t elapsed = replay_virtual_ms;
    ReplayRow row;
    // 再生時刻に達した行をまとめて反映する（描画等で遅れた場合の取りこぼしを防ぐ）
    while (replay_available() && replay_peek_t_ms() <= elapsed) {
      if (!replay_pop(&row)) break;
      apply_replay_row(&row);
      s_replay_rows_pass++;
    }

    // ★ 1 行も再生できないまま末尾に来た（データ行が無い・全部読めない・FLIGHT ONLY で全部止まっている）。
    //   ループ再生に回すと開き直しと "REPLAY start" のログを際限なく繰り返すので、ここで解除する（2026-11-14、BUG-104）
    if (replay_eof && !replay_available() && s_replay_rows_pass == 0 &&
        replay_seen_seq == replay_init_seq &&
        !isTaskInQueue(TASK_INIT_REPLAY) && !isTaskRunning(TASK_INIT_REPLAY)) {
      set_replaymode(false);
      set_replay_filename("");
      enqueueTask(createPlayMultiToneTask(330, 200, 2, 3));
      enqueueTask(createLogSdTask(get_replay_flight_only()
                                  ? "REPLAY canceled: no rows to play (FLIGHT ONLY: never moving?)"
                                  : "REPLAY canceled: no rows to play"));
      return;
    }

    if (replay_eof && !replay_available()) {
      // ファイル末尾に到達 → 先頭に戻ってループ再生する
      // （キュー内・実行中の両方を確認しないと、Core1 が処理中の間に二重投入してしまう）
      if (!isTaskInQueue(TASK_INIT_REPLAY) && !isTaskRunning(TASK_INIT_REPLAY))
        enqueueTask(createInitReplayTask());
    } else if (replay_buffer_has_space() &&
               // 高速再生ほど消費が速いので補充間隔も倍率で詰める
               millis() - last_replay_request > (REPLAY_REQ_INTERVAL_MS / (uint32_t)get_replay_speed()) &&
               !isTaskInQueue(TASK_LOAD_REPLAY) && !isTaskRunning(TASK_LOAD_REPLAY)) {
      last_replay_request = millis();
      enqueueTask(createLoadReplayTask());  // Core1 にバッファの補充を依頼
    }
    return;
  }

  // ============================================================
  // 通常モード (UBX): handle_navpvt() がセットした ubx_pvt_updated フラグを処理する
  // ============================================================
  if (ubx_pvt_updated) {
    ubx_pvt_updated = false;
    last_gnss_time = millis();
    // ★ ミラー中は自機（ボート）の NAV-PVT で刻みを立てない。刻みは電波のフレームが作る
    //   （gnss_new_location_arrived()）。立てると 1Hz で変わる機体の方位を
    //   ボートの 2Hz ＋ 電波の 1Hz で旋回角速度の窓へ押し込み、窓の長さがばらついて
    //   旋回音が揺れる。位置のほうも、送信機が fix していないフレームを止めた意味が無くなる。
    if (!is_demo_active() && !link_mirror_active()) {
      if (ubx_pos_valid) new_location_arrived = true;
      newcourse_arrived = true;
    }
    // ★ ここは**自機の分**（maxgs_own）。ミラー中も入れる（2026-11-23〜）。送信機の分は上のミラー分岐で
    //   maxgs_link へ入れていて、画面にはいま出している方だけを出す（maxgs_shown()）ので混ざらない。
    // ★ 受信モードで受信が切れている（NO SIGNAL）間は、送信機の分の「続き」を断つ（受信が戻った最初のフレームを、
    //   切れる前のフレームと組にしない。2 エポック続けて、の約束）。
    // ★ 入れるのは 3D フィックス・gnssFixOK・sAcc が MAXGS_SACC_MAX_MPS 以下のエポックだけ
    //   （ESKF への速度観測と同じ考え方。理由は feed_maxgs）。
    // ★ デモ中は実機の速度を入れない（2026-11-14、BUG-102）。入れると、画面の他の数字はデモなのに MAX G/S だけが
    //   実機（机の上や車）の値になる。デモの速度は gnss_new_location_arrived() が update_maxgs() で入れている。
    if (!is_demo_active())
      feed_maxgs(maxgs_own, stored_gs, gsa_fixtype >= 3 && ubx_gnssFixOK &&
                                       ubx_sacc_mmps * 1e-3f <= MAXGS_SACC_MAX_MPS);
    if (!link_mirror_active()) feed_maxgs(maxgs_link, 0.0f, false);

    if (stored_truetrack < 0 || stored_truetrack > 360) {
      DEBUGW_P(20250923,"ERROR:MT");
      DEBUGW_PLN(20250923,stored_truetrack);
      enqueueTask(createLogSdfTask("ERR truetrack=%.1f (forced 0)", stored_truetrack));
      stored_truetrack = 0;
    }

    try_enque_savecsv();
    // gnss_fix_millis は handle_navpvt() 内で ubx_cs 確定直後に記録済みのためここでは不要。

    // 初回 GNSS 時刻取得時の SD ログ（1回だけ）
    if (ubx_time_valid && ubx_date_valid) {
      static bool first_time_logged = false;
      if (!first_time_logged) {
        first_time_logged = true;
        enqueueTask(createLogSdfTask("GNSS TIME: %04d-%02d-%02d %02d:%02d:%02d UTC",
          ubx_year, ubx_month, ubx_day, ubx_hour, ubx_min, ubx_sec));
      }
    }
  }

  if (ubx_sat_updated) {
    ubx_sat_updated = false;
    // DOP ログは handle_navdop() 内で実施済みのため、ここでは satelite staleness のみ管理
  }
  // ★ 30 秒受けていない衛星を 1 秒ごとに消す（2026-11-14、BUG-101）。以前は NAV-SAT の受信の中でしか呼んでおらず、
  //   NAV-SAT が止まると GNSS DETAIL の空の図と衛星の一覧が古いまま固まっていた
  {
    static uint32_t s_sat_sweep_ms = 0;
    if (millis() - s_sat_sweep_ms >= 1000) {
      s_sat_sweep_ms = millis();
      removeStaleSatellites();
    }
  }
}


extern int max_adreading;  // display_tft.cpp で計測したバッテリー ADC 最大値

// GNSS データが揃っている場合、フライトログ CSV への保存タスクをキューに積む。
// 400ms に 1 回だけのクールダウン（2Hz GNSS に合わせてある）。
// UBX モード・リプレイモード共に ubx_* 変数を参照する（リプレイ中は gnss_loop() でミラー済み）。
// ★ リプレイ中は保存しない。**デモ中は保存する** — 書くのは生の stored_*（実 GNSS）で、
//   仮想機体の座標は混ざらない。軌跡だけはデモ側で登録済みなので add_latlon_track() を外す。
void try_enque_savecsv(){
  bool all_valid = true;
  if (ubx_pos_valid) {
    stored_fixtype = (stored_numsats > 0) ? 2 : 1;
  } else {
    DEBUG_PLN(20250923,"Location: Not Available");
    all_valid = false;
    stored_fixtype = 0;
  }
  // ★ リプレイでは日付を求めない（2026-11-14、BUG-107）。date の列は省いてよい作り（replay_parse_header）なのに、
  //   無い CSV では ubx_date_valid が立たず、航跡が 1 点も描かれなかった。リプレイ中は CSV に書かないので日付は使わない
  if (!ubx_date_valid && !replaymode_gnssoff) {
    DEBUG_PLN(20250923,"Date: Not Available");
    all_valid = false;
  }
  if (!ubx_time_valid) {
    DEBUG_PLN(20250923,"Time: Not Available");
    all_valid = false;
  }

  // 位置・日時が全て揃っていて、前回保存から 400ms 以上経過した時のみ保存（2Hz GNSS に合わせて調整）
  if(all_valid && millis() - last_gnss_save_time > 400){
    // デモと送信機の航跡は別の場所（gnss_new_location_arrived()）で登録済み。
    // ★ ここは自機の航跡。ミラー中も足す（2026-11-23〜）。ただし get_gnss_lat() はミラー中は**機体の位置**を返すので、
    //   ミラー中は自機の値（stored_*）を直接読む（ここは ubx_pos_valid＝自機の fix があるときだけ通る）。
    if(!is_demo_active()){
      const bool m = link_mirror_active();
      add_latlon_track(m ? stored_latitude : get_gnss_lat(), m ? stored_longitude : get_gnss_lon());
    }

    //リプレイは保存しない。
    if(!getReplayMode()){
      #ifndef RELEASE
      // 保存間隔の実測（デバッグ専用）。RELEASE では DEBUG_* が消えるので丸ごと除く。
      DEBUG_P(20250923,"SAVED!");
      static int lastsavedtime = 0;
      DEBUG_PLN(20250923,millis()-lastsavedtime);
      lastsavedtime = millis();
      #endif
      int year  = ubx_year;
      int month = ubx_month;
      int day   = ubx_day;
      int hour  = ubx_hour;
      utcToJst(&year, &month, &day, &hour);
      // ★ 無線のミラー中でも、自機 CSV には**自分の値**を書く。
      //   位置・速度・方位は生のグローバルを使っているので元々自機のまま。
      //   ここだけ accessor 経由なので、_raw 版を明示的に使う必要がある。
      float csv_pressure   = get_airdata_ok() ? get_airdata_pressure_raw() : 0.0f;
      float csv_kf_alt    = get_imu_altitude_msl_raw();  // KF推定高度 [m]（MSL基準）
      float csv_kf_vspeed = get_imu_vspeed_raw();   // KF推定上昇率 [m/s]
      // 実測の電圧を書く（リプレイ中の表示値ではない）。リプレイ再生中は
      // そもそもこのパスを通らないが、意図を明示するため get_input_voltage() を使う。
      // ★ SW OFF のまま USB で動いているあいだは電池電圧が読めない（power.h）→ 空欄にする。
      float csv_voltage   = power_sw_off_on_usb() ? NAN : get_input_voltage();
      enqueueTask(createSaveCsvTask(stored_latitude, stored_longitude, stored_gs, stored_truetrack,
        stored_gnss_altitude, csv_kf_alt, csv_kf_vspeed, csv_pressure, csv_voltage, stored_numsats,
        year, month, day, hour, ubx_min, ubx_sec, ubx_cs));

      last_gnss_save_time = millis();
    }
  }
}






// ★ ミラーを通さない、**この機体自身の**測位を返す。
//   受信モードの地図は機体の位置を中心に描くので、get_gnss_lat() などは
//   すべて機体の値に置き換わる。ボート自身を地図に出すにはここが要る。
//   fix が無ければ false（このとき lat/lon には何も書かない）。
bool gnss_own_fix_fresh() {
  return !replaymode_gnssoff && ubx_pos_valid &&
         (uint32_t)(millis() - gnss_fix_millis) < GNSS_FIX_TIMEOUT_MS;
}

bool gnss_get_own_fix(double &lat, double &lon, double &gs, double &track) {
    // ★ リプレイ中は返さない（2026-11-14、BUG-103）。apply_replay_row() が CSV の位置と速度を ubx_pos_valid・stored_* に
    //   入れるので、再生した飛行を自機の動きと取り違え、詳細画面から地図へ勝手に戻る・自動調光・充電の警告の抑止が働いていた
    if (replaymode_gnssoff) return false;
    if (!ubx_pos_valid) return false;
    if (stored_latitude == 0 && stored_longitude == 0) return false;
    lat   = stored_latitude;
    lon   = stored_longitude;
    gs    = stored_gs;
    track = stored_truetrack;
    return true;
}

// 現在の緯度を返す。
// デモモードや各デバッグシミュレーション設定が有効な場合は、実際の GNSS 座標の代わりに
// 設定した固定座標やオフセット座標を返す（settings.h の #define で切り替える）。
double get_gnss_lat() {
  if (link_mirror_active()) return link_get_lat();
  if (is_demo_active()) {
    return demo_lat;
  }
#ifdef DEBUG_GNSS_SIM_BIWAKO
  return PLA_LAT;
#endif
#ifdef DEBUG_GNSS_SIM_SHINURA
  int timeelapsed = ((int)(millis()/1000)) % 20000;
  return SHINURA_LAT + timeelapsed / 1600.0;
#endif
#ifdef DEBUG_GNSS_SIM_SAPPORO
  return SAPPORO_LAT;
#endif
#ifdef DEBUG_GNSS_SIM_SHISHI
  return SHISHI_LAT;
#endif
#ifdef DEBUG_GNSS_SIM_SHINURA2BIWA
  return PLA_LAT + stored_latitude - SHINURA_LAT+0.02;
#endif
#ifdef DEBUG_GNSS_SIM_OSAKA2BIWA
  return PLA_LAT + stored_latitude - OSAKA_LAT;
#endif

#ifdef DEBUG_GNSS_SIM_SHINURA2OSAKA
  return OSAKA_LAT + stored_latitude - SHINURA_LAT;
#endif

  return stored_latitude;
}

double get_gnss_lon() {
  if (link_mirror_active()) return link_get_lon();
  if (is_demo_active()) {
    return demo_lon;
  }

#ifdef DEBUG_GNSS_SIM_BIWAKO
  return PLA_LON;
#endif
#ifdef DEBUG_GNSS_SIM_SHINURA
  int timeelapsed = ((int)(millis()/1000)) % 20000;
  return SHINURA_LON + timeelapsed / 16000.0;
#endif
#ifdef DEBUG_GNSS_SIM_SAPPORO
    return SAPPORO_LON;
#endif
#ifdef DEBUG_GNSS_SIM_SHISHI
    return SHISHI_LON;
#endif
#ifdef DEBUG_GNSS_SIM_SHINURA2BIWA
  return PLA_LON + stored_longitude - SHINURA_LON-0.03;
#endif
#ifdef DEBUG_GNSS_SIM_OSAKA2BIWA
  return PLA_LON + stored_longitude - OSAKA_LON;
#endif

#ifdef DEBUG_GNSS_SIM_SHINURA2OSAKA
  return OSAKA_LON + stored_longitude - SHINURA_LON;
#endif

  return stored_longitude;
}


double get_gnss_mps() {
  if (link_mirror_active()) return link_get_gs();
  if (is_demo_active()) {
    return demo_mps;
  }
  return stored_gs;
}

// 最大 G/S getter 関数群
// いま画面に出している方（ミラー中は送信機の分、それ以外は自機の分）を返す
float get_maxgs()           { return maxgs_shown().all; }
int   get_maxgs_hour()      { return maxgs_shown().all_hour; }
int   get_maxgs_min()       { return maxgs_shown().all_min; }
float get_maxgs_5min()      { return maxgs_shown().m5; }
int   get_maxgs_5min_hour() { return maxgs_shown().m5_hour; }
int   get_maxgs_5min_min()  { return maxgs_shown().m5_min; }


// GNSS モジュールと「いま」通信できているか。
// ★★ **一度でも受信したか、ではない。** GNSS_CONN_TIMEOUT_MS のあいだバイトが
//   届かなければ false を返す。飛行中にコネクタが抜けたり配線が切れたりしても
//   画面が正常なまま航法を続けるのを防ぐため（表示は
//   draw_gnss_disconnect_warning()、ログは GPS_TFT_map.ino の遷移検出）。
// ★ 起動直後（まだ 1 バイトも来ていない）も false。従来と同じ。
bool gnss_ever_connected() { return gnss_connection; }

bool get_gnss_connection() {
  if (!gnss_connection) return false;
  return (uint32_t)(millis() - gnss_last_byte_ms) < GNSS_CONN_TIMEOUT_MS;
}
// gnss_setup() 初回呼び出しの UBX 設定コマンドが全部 ACK されたか（起動画面の進捗表示用）
bool get_gnss_cfg_ok() {
  return gnss_cfg_ok;
}
bool get_gnss_fix() {
  if (link_mirror_active()) return link_get_fix_ok();
  if(is_demo_active()){
    return get_gnss_numsat() != 0;
  }
  if(stored_fixtype >= 1){
    return true;
  }
  return false;
}

// gnss.h の説明。ミラー中は機体の fix と「機体の GNSS が抜けた」（LINK_ST_GNSS_LOST）を見る。自機は、GNSS が黙っている
// （未接続。リプレイ・デモを除く）ときも fix なしとみなす（stored_fixtype は最後の値のまま残るため）。
bool gnss_shown_no_fix() {
  if (link_mirror_active())
    return !link_get_fix_ok() || (link_sender_status() & LINK_ST_GNSS_LOST) != 0;
  if (!getReplayMode() && !is_demo_active() && !get_gnss_connection()) return true;
  return !get_gnss_fix();
}

double get_gnss_altitude() {
  if (link_mirror_active()) return link_get_gnss_altitude();
  return stored_gnss_altitude;
}


double get_gnss_truetrack() {
  if (link_mirror_active()) return link_get_truetrack();
  #ifdef DEBUG_GNSS_SIM_SHINURA
    return 40 + (38.5 + sin(millis() / 2100.0)) * sin(millis() / 3000.0);
  #endif
  if (is_demo_active()) {
    return demo_truetrack;
  }
  return stored_truetrack;     // Heading in degrees;
}


int get_gnss_numsat() {
  if (link_mirror_active())
    return link_has_value(RHAVE_NUMSAT) ? link_get_numsat() : GNSS_NUMSAT_UNKNOWN;
  if(is_demo_active()){
    return (int)(20.0*sin(millis()/5000))+20;
  }else if(getReplayMode()){
    // CSV に numsat 列があればその値を使う。無い場合は「衛星情報なし」（GNSS_NUMSAT_UNKNOWN）を返す。
    if(replay_has_value(RHAVE_NUMSAT))
      return stored_numsats;
    return GNSS_NUMSAT_UNKNOWN;
  }
  return stored_numsats;
}

// 60 秒ログ（.ino の periodic_log_tick）から呼ぶ。1 分ぶんの受信状態を `grf` の 1 行にして空にする。
// 列: n=MON-RF の数 / jam50=jamInd>=50 の数 / jmax / agc=平均(最小-最大) / noise=平均 /
//     cno=C/N0 上位4/全体 の平均 / trk=追尾衛星の平均 / used=使用衛星の平均 / fix=Fix していた割合
// ★ 並びを変えたら Re:PONS も合わせる（上の GnssRfMinute の説明）。
void gnss_log_rf_minute() {
  const GnssRfMinute m = s_rfmin;   // Core0 だけが触るので、写して空にするだけでよい
  s_rfmin = {};
  if (replaymode_gnssoff) return;
  if (m.n == 0) {
    enqueueTask(createLogSdfTask("grf n=0 (no MON-RF)"));
    return;
  }
  enqueueTask(createLogSdfTask("grf n=%u jam50=%u jmax=%u agc=%lu(%u-%u) noise=%lu cno=%.1f/%.1f trk=%.1f used=%.1f fix=%u%%",
    (unsigned)m.n, (unsigned)m.jam50, (unsigned)m.jmax,
    (unsigned long)(m.agc_sum / m.n), (unsigned)m.agc_min, (unsigned)m.agc_max,
    (unsigned long)(m.noise_sum / m.n),
    m.cno_n ? m.cno4_sum / m.cno_n : 0.0f, m.cno_n ? m.cnoall_sum / m.cno_n : 0.0f,
    (float)m.trk_sum / m.n, (float)m.used_sum / m.n, (unsigned)(100u * m.fix_n / m.n)));
}
