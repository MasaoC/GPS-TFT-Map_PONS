// ============================================================
// File    : mysd.cpp
// Project : PONS v7 (Pilot Oriented Navigation System for HPA)
// Role    : SDカード操作の実装（全処理はCore1で実行）。
//           SdFatライブラリによるファイル読み書き、
//           設定ファイル保存/読込、CSVフライトログ追記、
//           飛行CSVのリプレイ再生（列名索引パーサ・先読みリングバッファ）、
//           Core1タスクキューのエンキュー/デキュー管理。
//           地図画像(BMPタイル)のロードはベクタ地図への移行に伴い廃止した。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/11/26
// ============================================================
// SD card read and write programs.
// All process regarding SD card access are done in Core1.(#2 core)

#include <SPI.h>

#include "mysd.h"
#include "src/navdata.h"
#include "gnss.h"      // gnss_get_own_fix()（received/ に自機位置と距離を書くため）
#include "settings.h"
#include "imu.h"
//#define DISABLE_FS_H_WARNING
#include "SdFat.h"
// ★ SdFat は 2.3.1 以上。2.3.0 の RP2040/RP2350 SDIO（PioSdioCard.cpp の pioInit()）は、PIO を選ぶ
//   判定に未初期化の値を渡していて、RP2350 では PIO を取れないまま進むことがある（起動時の SD INIT が
//   err=0x01・300ms で外れる。カードは関係ない。CMD0 は応答を待たないので PIO が死んでいてもここまで進む）。
//   2.3.1（2025-08）で直った。古い版で黙って焼かないように止める。
//   ※ 2.3.1 は Arduino の Library Manager に載っていない（同梱の pioasm.exe で登録を弾かれている）。
//     GitHub の 2.3.1 を libraries/SdFat に手で入れる（古い SdFat は libraries の外へ出すこと）。
#if !defined(SD_FAT_VERSION) || SD_FAT_VERSION < 20301
#error "SdFat 2.3.1 以上が必要。Library Manager には無いので GitHub の 2.3.1 を入れる（mysd.cpp の include 部の説明を参照）"
#endif
#include "src/sound.h"
#include "attitude.h"
#include "ias.h"       // 大きい枠の設定（header_tas）・飛行 CSV の tas_mps / hdr 列
#include "link.h"
#include "link_assist.h"  // settings.txt の link_assist（GNSS の時刻の助け合い）
#include "e220.h"      // E220_CH_MAX_ALL（settings.txt の CH の範囲）
#include "backlight.h" // 飛行 CSV の lux / backlight 列
#include "power.h"     // 過放電ラッチの裏コマンド解除（setup_sd）
#include "src/imulog.h" // SD 再初期化時の生 IMU ログハンドル破棄
#include "src/dest_csv_rules.h"  // Re:PONS から destinations.csv を書き直すときの行の決まり
#include "rtc_backup.h"   // GNSS のバックアップ電池の推定の記録（rtc_backup_load_sd / save_sd）
#include "gnss_dbd.h"     // GNSS の航法データベースの記録（gnss_dbd_load_sd / save_sd）
#include "pico/unique_id.h"  // 記録に本体の固有 ID を入れる（SD を別の機体へ差し替えたときに読まない）

#define MAX_SETTING_LENGTH 32
#define MAX_LINE_LENGTH (MAX_SETTING_LENGTH * 2 + 2) // ID:value ペア + 区切り文字・改行のバッファサイズ


SdFs SD;                     // SdFat ライブラリのファイルシステムオブジェクト
volatile bool sdInitialized = false;  // SD カードの初期化が完了しているか（Core0/Core1 両方から参照）
volatile bool sdError = false;        // SD アクセス中にエラーが発生したか（Core0/Core1 両方から参照）
volatile bool sd_setup_complete = false;  // Core1 の setup_sd() が完了したことを示すフラグ（Core0 が待機に使用）

// Web Serial 通信状態フラグ
volatile bool webserial_connected = false;
volatile bool webserial_cancel_requested = false;
volatile uint32_t webserial_session = 0;   // PONS:CONNECT で PC 接続に入るたびに Core0 が増やす（SD の空き容量を接続ごとに 1 回数える）
#define LOGFILE_NAME "log.txt"

// ---- 処理時間計測変数（IMU の読み出しを飢えさせない調査用、デバッグビルドのみ） ----
#ifndef RELEASE
TimingStat ts_savecsv_flush = TSTAT_INIT("C1_savecsv_flush");
extern volatile bool c0_is_redrawing;  // Core0 描画中フラグ（重複検出用）
volatile uint32_t _c1_overlap_count = 0;  // Core0描画中にCore1重処理が重なった回数（Core1 が加算、Core0 が表示）
#endif

unsigned long lasttrytime_sd = 0; // SD エラー時の最後の再試行時刻（10秒ごとにリトライする）
bool headerWritten = false;       // CSV ファイルにヘッダ行を書いたか（1フライト1回だけ書く）

// CSV ファイル名の生成に使う起動時の日時（初回書き込み時に確定する）
int fileyear = 0;//意図的に0で初期化して、最初のGNSS時刻取得時に確定させる。変えるな。
int filemonth;
int fileday;
int filehour;
int fileminute;
int filesecond;


// ============================================================
// Core0↔Core1 間タスクキュー（ミューテックス保護）
//
// Core0（表示・GNSS・ボタン）から Core1（SD・音声）へ
// 非同期で処理を依頼するためのリングバッファ。
//   - enqueueTask(): Core0 がタスクを積む
//   - dequeueTask(): Core1 がタスクを取り出して実行
//   - taskQueueMutex でアトミック操作を保証
// ============================================================
TaskQueue taskQueue;               // タスクのリングバッファ本体
mutex_t taskQueueMutex;            // タスクキューへのアクセスを保護するミューテックス
Task currentTask;                  // Core1 が現在実行中のタスク（isTaskRunning() で参照）


void log_sd(const char* text);
void log_sdf(const char* format, ...);
void dateTime(uint16_t* date, uint16_t* time);



// ============================================================
// SD カード設定ファイル（settings.txt）の管理
//
// ファイル形式: テキスト、1 行に 1 項目、"id:value\n" の形式
//   例:
//     volume:50
//     destination:PLATHOME
//     navigation_mode:INTO
//     scaleindex:2
//
// SDSetting 構造体が id（識別子文字列）と setter/getter を持ち、
// loadSettings() / saveSettings() がこのテーブルを走査して一括処理する。
// 新しい設定項目を追加するときはこの配列に 1 行追加するだけでよい。
// ============================================================
// ---- PONS Link（機体⇄ボート無線）----
// 電波の ch / profile は「数値を保存するだけ」で、意味は無線層（e220.cpp）が決める。
// LoRa では ch = E220 のチャネル(0/3/6/9/12 とアッパーの 15/21/27)、profile = SF のプリセット(0=SF7 … 4=SF11)。
void getLinkMode(char* b, size_t n)      { snprintf(b, n, "%u", link_mode_setting); }
void setLinkMode(const char* v) {
  int m = atoi(v);
  // 壊れた設定ファイルで機体が勝手に受信モードになる事故を防ぐため、
  // 範囲外は必ず OFF に倒す（docs/pons_link.md §1）。
  link_mode_setting = (m >= 0 && m <= LINK_MODE_RX) ? (uint8_t)m : LINK_MODE_OFF;
}
void getLinkRadioCh(char* b, size_t n)   { snprintf(b, n, "%u", link_radio_ch); }
void setLinkRadioCh(const char* v) {
  int c = atoi(v);
  if (c < 0 || c > E220_CH_MAX_ALL) return;
  // ★ 使うのは 0/3/6/9/12 と、アッパーの 15/21/27 だけ（link_proto.h の LINK_RADIO_CHS）。以前の版で
  //   間の CH を保存していたら一番近いものへ寄せ、起動の末尾で知らせる（link_announce_mode）。
  //   ここは Core1 で走るので、音とログはここでは出さない。
  const uint8_t s = link_radio_ch_snap(c);
  if (s != c) link_note_radio_ch_snapped((uint8_t)c);
  link_radio_ch = s;
}
void getLinkRadioProf(char* b, size_t n) { snprintf(b, n, "%u", link_radio_profile); }
void setLinkRadioProf(const char* v) {
  int p = atoi(v);
  if (p >= 0 && p < LINK_PROFILE_COUNT) link_radio_profile = (uint8_t)p;
}

// ★ グループ。**既定は A で、git に載る雛形も A のまま。**
//   実際の値は各機の SD カードにだけ置く（link_proto.h の設計方針）。
// ★ A〜D の文字で書く（小文字も可）。2026-11-07 までは 0〜255 の数字だった。
//   **数字を含めてそれ以外は A にして、log.txt に残す**（黙って既定へ戻すと、書いたつもりで
//   効いていない状態になる。docs/pons_tas.md §5.2）。
void getLinkGroup(char* b, size_t n)     { snprintf(b, n, "%c", link_group_letter(link_group)); }
void setLinkGroup(const char* v) {
  const char c = (v && v[0]) ? (char)toupper((unsigned char)v[0]) : '\0';
  if (c >= 'A' && c <= (char)('A' + LINK_GROUP_MAX) && (v[1] == '\0' || isspace((unsigned char)v[1]))) {
    link_group = (uint8_t)(c - 'A');
  } else {
    link_group = LINK_GROUP_DEFAULT;
    log_sdf("SETTINGS link_group='%s' is not A-D, using %c", v ? v : "", link_group_letter(link_group));
  }
}

// GNSS の時刻の助け合い（LoRa。link_assist.cpp。2026-11-13〜）。ON / OFF。既定 ON。
// ★ OFF にすると、機体の聞く窓・ボートの提供と要求・テレメトリからの時刻を全部止める（計画書 §1.2）。
//   知らない値は ON に倒し、log.txt に残す（書いたつもりで効いていない、に気づけるように）。
void getLinkAssist(char* b, size_t n) { strlcpy(b, link_assist_setting ? "ON" : "OFF", n); }
void setLinkAssist(const char* v) {
  if (v && !strncasecmp(v, "OFF", 3))     link_assist_setting = 0;
  else if (v && !strncasecmp(v, "ON", 2)) link_assist_setting = 1;
  else { link_assist_setting = 1; log_sdf("SETTINGS link_assist='%s' is not ON/OFF, using ON", v ? v : ""); }
}

// 輝度スイッチ Low のときの明るさの曲線（設定画面の AUTO Brightness）。ECO / BRIGHT。
// ★ 知らない値は ECO に倒す（backlight_set_auto_mode）。項目が無い古い settings.txt も既定の ECO のまま。
void getAutoBrightness(char* b, size_t n) {
  strlcpy(b, backlight_get_auto_mode() == BL_AUTO_BRIGHT ? "BRIGHT" : "ECO", n);
}
void setAutoBrightness(const char* v) {
  backlight_set_auto_mode(strcmp(v, "BRIGHT") == 0 ? BL_AUTO_BRIGHT : BL_AUTO_ECO);
}

SDSetting settings[] = {
  {"volume",          setVolume,         getVolume},
  {"vario_volume",    setVarioVolume,    getVarioVolume},
  {"vario_inhibit",   setVarioInhibit,   getVarioInhibit},
  {"destination",     setDestination,    getDestination},
  {"navigation_mode", setNavigationMode, getNavigationMode},
  {"scaleindex",      setScaleIndex,     getScaleIndex},
  {"upward_mode",     setUpwardMode,     getUpwardMode},
  {"auto_brightness", setAutoBrightness, getAutoBrightness},
  {"kf_q_vel",        setKfQVel,         getKfQVel},
  {"kf_q_bias",       setKfQBias,        getKfQBias},
  {"kf_R",            setKfR,            getKfR},
  {"level_roll",      setLevelRoll,      getLevelRoll},
  {"level_pitch",     setLevelPitch,     getLevelPitch},
  {"pitch_target",    setPitchTarget,    getPitchTarget},
  {"rpy_functions",   setRpyFunctions,   getRpyFunctions},
  {"auto_roll_trim",  setAutoRollTrim,   getAutoRollTrim},
  {"wind_estimate",   setWindEstimate,   getWindEstimate},
  {"header_tas",      setHeaderIas,      getHeaderIas},
  {"roll_target",     setRollTarget,     getRollTarget},
  {"needs_apply",     setNeedsApply,     getNeedsApply},
  {"calib_date",      setCalibDate,      getCalibDate},
  {"calib_time",      setCalibTime,      getCalibTime},
  {"airspeed_v0",     setAirspeedV0,     getAirspeedV0},
  {"airspeed_k",      setAirspeedK,      getAirspeedK},
  {"airspeed_weight_kg", setAirspeedWeightKg, getAirspeedWeightKg},
  {"airspeed_min",    setAirspeedMin,    getAirspeedMin},
  {"airspeed_max",    setAirspeedMax,    getAirspeedMax},
  {"roll_trim",       setRollTrim,       getRollTrim},
  {"auto10k_status",  setAuto10kStatus,  getAuto10kStatus},
  {"link_mode",       setLinkMode,       getLinkMode},
  {"link_radio_ch",   setLinkRadioCh,    getLinkRadioCh},
  {"link_radio_prof", setLinkRadioProf,  getLinkRadioProf},
  {"link_group",      setLinkGroup,      getLinkGroup},
  {"link_assist",     setLinkAssist,     getLinkAssist}
};
const int numSettings = sizeof(settings) / sizeof(settings[0]);
extern volatile int sound_volume;
extern volatile int vario_volume;
extern volatile bool vario_inhibit;
extern int destination_mode;
extern volatile int scaleindex;  // 実体は GPS_TFT_map.ino（volatile）。宣言側も合わせる
extern double scalelist[6];
extern double scale;
extern int upward_mode;  // display_tft.cpp で定義。0=TRACKUP, 1=NORTHUP


// settings.new に書き切ってから、いまの settings.txt を settings.tmp に退避して入れ替える。
// 入れ替えに失敗したら退避した設定を復元する。settings.new は起動時の復元に使わない。
#define SETTINGS_FILE     "settings.txt"
#define SETTINGS_TMP_FILE "settings.tmp"
#define SETTINGS_NEW_FILE "settings.new"
static constexpr char AIRSPEED_WEIGHT_KEY[] = "airspeed_weight_kg";

static bool restore_settings_file() {
  if (SD.exists(SETTINGS_FILE) || !SD.exists(SETTINGS_TMP_FILE)) return true;
  const bool ok = SD.rename(SETTINGS_TMP_FILE, SETTINGS_FILE);
  log_sdf("settings.txt missing, restored from settings.tmp: %s", ok ? "ok" : "FAILED");
  return ok;
}

static bool save_settings_file(float weight_kg) {
  if (!restore_settings_file()) return false;
  FsFile file;
  if (!file.open(SETTINGS_NEW_FILE, O_WRONLY | O_CREAT | O_TRUNC)) {
    DEBUGW_PLN(20250401,"Failed to open settings.new for writing");
    return false;
  }

  char value[MAX_SETTING_LENGTH];
  bool ok = true;
  for (int i = 0; i < numSettings; i++) {
    if (weight_kg > 0.0f && strcmp(settings[i].id, AIRSPEED_WEIGHT_KEY) == 0) {
      snprintf(value, sizeof(value), "%.2f", weight_kg);
    } else {
      settings[i].getter(value, MAX_SETTING_LENGTH);
    }
    ok &= file.print(settings[i].id) > 0;
    ok &= file.print(":") > 0;
    file.print(value);   // 空の値もある（0 文字は失敗ではない）
    ok &= file.print("\n") > 0;
  }
  ok &= !file.getWriteError();
  ok &= file.close();
  if (!ok) {
    SD.remove(SETTINGS_NEW_FILE);
    log_sd("ERR settings save: write failed (settings.txt kept)");
    return false;
  }
  if ((SD.exists(SETTINGS_TMP_FILE) && !SD.remove(SETTINGS_TMP_FILE)) ||
      (SD.exists(SETTINGS_FILE) && !SD.rename(SETTINGS_FILE, SETTINGS_TMP_FILE))) {
    SD.remove(SETTINGS_NEW_FILE);
    log_sd("ERR settings save: cannot back up settings.txt");
    return false;
  }
  if (!SD.rename(SETTINGS_NEW_FILE, SETTINGS_FILE)) {
    restore_settings_file();
    SD.remove(SETTINGS_NEW_FILE);
    log_sd("ERR settings save: cannot install settings.new");
    return false;
  }
  if (SD.exists(SETTINGS_TMP_FILE)) SD.remove(SETTINGS_TMP_FILE);
  DEBUG_PLN(20250401,"Settings saved to settings.txt");
  return true;
}

bool saveSettings() { return save_settings_file(0.0f); }

// Auto10km のフェーズだけは、全部の行を読み終えてから反映する（1.24〜。目的地の行との順番に依存しないため）。
static bool s_a10k_loading = false;   // loadSettings() の行を読んでいる間（Core1 だけが触る）
static int  s_a10k_loaded  = -1;      // 読んだフェーズ（-1 = 行が無い）

// ★ 起動時に SD を掴めず飛行中に初めて読めたときは、この起動の間に位置で決まったフェーズを、保存してあった古い値で
//   上書きしない（復路の 8km で往路に戻る・往路の途中で復路になる、が音も無く起きて逆を指すため）。決まっていなければ
//   保存した値を使う（復路で再起動した直後。距離だけでは往路と復路を区別できない）。
// ★ ここだけで止める。setAuto10kStatus() で止めると、Re:PONS の本体設定からの変更（SETTINGS_SET）まで効かなくなる。
static void finish_auto10k_load() {
  s_a10k_loading = false;
  if (s_a10k_loaded < 0) return;
  if (!auto10k_phase_fixed_for(currentdestination)) {
    restore_auto10k_status(s_a10k_loaded);
    return;
  }
  const int now = get_auto10k_status_flight();
  if (now == s_a10k_loaded) return;
  log_sdf("AUTO10K %s kept (saved %s ignored: already fixed by position)",
          now == AUTO10K_INTO ? "INTO" : "AWAY", s_a10k_loaded == AUTO10K_INTO ? "INTO" : "AWAY");
  enqueueTask(createSaveSettingTask());   // SD に古い値を残さない（次の再起動で逆になる）
}

// settings.txt から設定を読み込み、各 setter を呼んで反映する。
// ファイルを 1 文字ずつ読んで行を組み立て、"id:value" 形式でパースする。
// ファイル末尾に改行がない場合も処理できるよう、ループ後に残余バッファをチェックする。
bool loadSettings() {
  if (!restore_settings_file()) return false;
  FsFile file = SD.open(SETTINGS_FILE, FILE_READ);
  if (!file) {
    DEBUGW_PLN(20250401,"Failed to open settings.txt for reading");
    return false;
  }
  s_a10k_loading = true;
  s_a10k_loaded  = -1;

  char line[MAX_LINE_LENGTH];
  char settingId[MAX_SETTING_LENGTH];
  char value[MAX_SETTING_LENGTH];
  int linePos = 0;

  while (file.available()) {
    char c = file.read();
    // ★ CR も行の終わりとして扱う。**settings.txt は人が PC で編集する**
    //   （link_group など）ので、Windows のエディタが CRLF で保存すると値の末尾に
    //   \r が残る。atoi() を通す設定は無事だが、strcmp で比べるものが全部外れて
    //   ナビモード・目的地・vario_inhibit が黙って既定へ戻っていた。
    //   CRLF なら \r で行を切り、続く \n は空行（コロン無し）として捨てられる。
    if (c == '\n' || c == '\r' || linePos >= MAX_LINE_LENGTH - 1) {
      line[linePos] = '\0'; // Null-terminate the line
      linePos = 0;

      // Parse line into settingId and value
      char* colon = strchr(line, ':');
      if (colon) {
        *colon = '\0'; // Split at colon
        strncpy(settingId, line, MAX_SETTING_LENGTH);
        settingId[MAX_SETTING_LENGTH - 1] = '\0';
        strncpy(value, colon + 1, MAX_SETTING_LENGTH);
        value[MAX_SETTING_LENGTH - 1] = '\0';

        // Find and apply the setting
        for (int i = 0; i < numSettings; i++) {
          if (strcmp(settings[i].id, settingId) == 0) {
            settings[i].setter(value);
            break;
          }
        }
      }
    } else {
      line[linePos++] = c;
    }
  }



  // Handle last line if not newline-terminated
  if (linePos > 0) {
    line[linePos] = '\0';
    char* colon = strchr(line, ':');
    if (colon) {
      *colon = '\0';
      strncpy(settingId, line, MAX_SETTING_LENGTH);
      settingId[MAX_SETTING_LENGTH - 1] = '\0';
      strncpy(value, colon + 1, MAX_SETTING_LENGTH);
      value[MAX_SETTING_LENGTH - 1] = '\0';

      for (int i = 0; i < numSettings; i++) {
        if (strcmp(settings[i].id, settingId) == 0) {
          settings[i].setter(value);
          break;
        }
      }
    }
  }

  file.close();
  // 設定どうしの整合を取る（roll_trim と needs_apply の関係など）。
  // 行の順序に依存しないよう、全部読み終えてから呼ぶ。
  attitude_finish_settings_load();
  finish_auto10k_load();
  DEBUG_PLN(20250508,"Settings loaded from settings.txt");
  return true;
}



// ============================================================
// 設定項目ごとの setter / getter の実装
// setter: 文字列を受け取り、該当するグローバル変数に変換・格納する。
// getter: グローバル変数を文字列に変換して buffer に書き込む。
// ============================================================

// ============================================================
//  settings.txt の値を読む（検証つき）
// ============================================================
// ★ **atoi() / atof() を直接使ってはいけない。** どちらも数字でない文字列に 0 を返す。
//   音量では 0 が「消音」、角度では 0 がまっとうな値なので、行が壊れているだけなのに
//   黙って音が消える／ゼロ点が失われる。PONS は警報装置なので、これは一番避けたい。
//
// ★ **範囲外を丸めたときも必ずログに残す。** 丸めた結果がたまたま正常な値に見えると
//   （volume:-5 → 0 = 消音）、設定ミスに現場で気づけない。
//   「読めなかった」と「丸めた」を区別して log.txt へ書く。
//
// 戻り値: その値を採用してよいか（false = 既定値のまま残す）
// ★ ここからの設定の読み取り（setter）は Core1 の loadSettings() からしか呼ばれないので、ログは log_sdf() で
//   直接書く。キュー（TASK_QUEUE_SIZE = 40）へ積むと、読み込みの間は Core1 が消費しないので、壊れた行が多いと溢れ、
//   起動時に Core0 が積んだ音まで捨てられていた（2026-11-10 まで。setLinkGroup() は前から直接書いていた）。
static bool read_setting_int(const char* id, const char* value, int lo, int hi, int* out) {
  char* end = nullptr;
  const long v = strtol(value, &end, 10);
  if (end == value) {                               // 数字が 1 文字も無い
    log_sdf("ERR %s(%s) not a number", id, value);
    return false;
  }
  // 末尾の空白は許す。CR/LF は loadSettings() が行の区切りとして落としているが、
  // ここだけ見ても正しく動くようにしておく（保険）。
  while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') end++;
  if (*end != '\0') {                               // 数字のあとにゴミが付いている
    log_sdf("ERR %s(%s) not a number", id, value);
    return false;
  }
  if (v < lo || v > hi) {
    *out = (int)(v < lo ? lo : hi);
    log_sdf("ERR %s(%s) range %d..%d -> %d", id, value, lo, hi, *out);
    return true;                                    // 丸めた値は使う（捨てるより素直）
  }
  *out = (int)v;
  return true;
}

// 同じく float 版。角度の設定はこちらを通す。
// ★ strtod() は "nan" / "inf" を**正しくパースしてしまう**ので明示的に弾く。
//   NaN はどの比較も false になるため、しきい値の警告に一つも引っかからないまま
//   姿勢機能だけが死ぬ。範囲のクランプは attitude.cpp 側にもあるが（将来の
//   呼び出し元への保険）、ログを出せるのはここだけなので範囲もここで見る。
static bool read_setting_float(const char* id, const char* value, float lo, float hi, float* out,
                               bool clamp = true) {
  char* end = nullptr;
  const double v = strtod(value, &end);
  bool bad = (end == value);
  if (!bad) {
    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') end++;
    if (*end != '\0') bad = true;                   // 数字のあとにゴミ
    else if (v != v)   bad = true;                  // NaN
    else if (v > 1e30 || v < -1e30) bad = true;     // ±inf / 桁あふれ
  }
  if (bad) {
    log_sdf("ERR %s(%s) not a number", id, value);
    return false;
  }
  if (v < lo || v > hi) {
    if (!clamp) {
      log_sdf("ERR %s(%s) outside %g..%g, ignored", id, value, (double)lo, (double)hi);
      return false;
    }
    *out = (float)(v < lo ? lo : hi);
    // %g: KF の係数（0.0005 など）が %.2f だと 0.00 に見えるため（2026-11-13〜）
    log_sdf("ERR %s(%s) range %g..%g -> %g",
            id, value, (double)lo, (double)hi, (double)*out);
    return true;
  }
  *out = (float)v;
  return true;
}

// 音量: 0〜SOUND_VOLUME_MAX。読めない値は既定値のまま残す（上のコメント参照）。
void setVolume(const char* value) {
  int v;
  if (!read_setting_int("volume", value, 0, SOUND_VOLUME_MAX, &v)) return;
  sound_volume = v;
  DEBUG_P(20250508,"Set volume to: ");
  DEBUG_PLN(20250508,sound_volume);
}

void getVolume(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%d", sound_volume);
}

// バリオメーター音量: 0〜SOUND_VOLUME_MAX。こちらも読めない値は既定値のまま。
void setVarioVolume(const char* value) {
  int v;
  if (!read_setting_int("vario_volume", value, 0, SOUND_VOLUME_MAX, &v)) return;
  vario_volume = v;
}

void getVarioVolume(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%d", vario_volume);
}

// バリオ抑止フラグ: "true" なら vario を完全無効化する（SDカード手動設定のみ）
void setVarioInhibit(const char* value) {
  vario_inhibit = (strcmp(value, "true") == 0);
}
void getVarioInhibit(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%s", vario_inhibit ? "true" : "false");
}

// ナビゲーションモード: "INTO" / "AWAY" / "AUTO10K" を destination_mode 定数に変換
void setNavigationMode(const char *value){
  if(strcmp(value,"INTO") == 0){
    destination_mode = DMODE_FLYINTO;
  }
  else if(strcmp(value,"AWAY") == 0){
    destination_mode = DMODE_FLYAWAY;
  }
  else if(strcmp(value,"AUTO10K") == 0){
    destination_mode = DMODE_AUTO10K;
  }else{
    DEBUGW_PLN(20250509,"ERR MODE");
  }
}
void getNavigationMode(char* buffer, size_t bufferSize) {
  if(bufferSize <= 0)
    return;
  if(destination_mode == DMODE_FLYINTO)
    strncpy(buffer,"INTO", bufferSize);
  else if(destination_mode == DMODE_FLYAWAY)
    strncpy(buffer,"AWAY", bufferSize);
  else if(destination_mode == DMODE_AUTO10K)
    strncpy(buffer,"AUTO10K", bufferSize);
  buffer[bufferSize - 1] = '\0';
}

// 目的地: 名前で extradestinations を線形探索して currentdestination インデックスを設定する。
// 見つからない場合はエラーログを残す（名前一致でのみ代入されるため負値や範囲外値は混入しない）。
void setDestination(const char* value) {
  for(int i = 0; i < destinations_count; i++){
    if(strcmp(extradestinations[i].name,value) == 0){
      currentdestination = i;
      return;
    }
  }
  DEBUGW_P(20250508,"ERR DEST:");
  DEBUGW_PLN(20250508,value);
  log_sdf("ERR setDestination(%s)",value);
}


void getScaleIndex(char* buffer, size_t bufferSize) {
  if(bufferSize <= 0)
    return;
  snprintf(buffer, bufferSize, "%d", scaleindex);
}

void setScaleIndex(const char* value) {
  int indexofsetting = atoi(value);
  if(indexofsetting >= 0 && indexofsetting < (sizeof(scalelist) / sizeof(scalelist[0]))){
    scaleindex = indexofsetting;
    scale = scalelist[scaleindex];
  }else{
    DEBUGW_P(20250508,"ERR scale index:");
    DEBUGW_PLN(20250508,indexofsetting);
    log_sdf("ERR scale index(%s)",value);
  }
}

// 地図方向モード（NORTHUP=1 / TRACKUP=0）の getter / setter
void getUpwardMode(char* buffer, size_t bufferSize) {
  if (bufferSize <= 0) return;
  snprintf(buffer, bufferSize, "%d", upward_mode);
}

void setUpwardMode(const char* value) {
  int mode = atoi(value);
  if (mode >= 0 && mode < 2) {  // 0=TRACKUP, 1=NORTHUP
    upward_mode = mode;
  }
}

// Kalman フィルター係数: 速度プロセスノイズ（デフォルト KF_Q_VEL）
// ★ 3 つとも read_setting_float() を通す（2026-11-13〜。BUG-66）。それまでは atof() で、"inf" が v > 0 を通って
//   KF を壊し、読めない値・桁外れの値もログに残らなかった。範囲は「明らかにあり得ない値を弾く」だけの広さ
//   （既定 KF_Q_VEL 0.02 / KF_Q_BIAS 0.0005 / KF_R 12。調整で振った範囲は Q_VEL 0.002〜2・R 1〜50）。
void setKfQVel(const char* value) {
  float v;
  if (read_setting_float("kf_q_vel", value, 1e-5f, 100.0f, &v))
    imu_set_kf_params(v, get_imu_kf_q_bias(), get_imu_kf_R());
}
void getKfQVel(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.6g", get_imu_kf_q_vel());
}

// Kalman フィルター係数: バイアスプロセスノイズ（デフォルト KF_Q_BIAS）
void setKfQBias(const char* value) {
  float v;
  if (read_setting_float("kf_q_bias", value, 1e-8f, 1.0f, &v))
    imu_set_kf_params(get_imu_kf_q_vel(), v, get_imu_kf_R());
}
void getKfQBias(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.6g", get_imu_kf_q_bias());
}

// Kalman フィルター係数: 気圧高度観測ノイズ [m²]（デフォルト KF_R）
void setKfR(const char* value) {
  float v;
  if (read_setting_float("kf_R", value, 1e-3f, 1e4f, &v))
    imu_set_kf_params(get_imu_kf_q_vel(), get_imu_kf_q_bias(), v);
}
void getKfR(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.6g", get_imu_kf_R());
}

// ---- 機体ゼロ点（マウント基準）のオフセット [度] ----
// マウント形状は固定なので、据え付け後に一度較正すれば以後は使い回せる。
// 設定画面の "Set Level 0deg" で更新し、ここで SD に永続化する。
void setLevelRoll(const char* value) {
  float v;
  if (!read_setting_float("level_roll", value,
                          -LEVEL_OFFSET_LIMIT_DEG, LEVEL_OFFSET_LIMIT_DEG, &v)) return;
  float r, p;
  attitude_get_level_offset(r, p);
  attitude_set_level_offset(v, p);
}
void getLevelRoll(char* buffer, size_t bufferSize) {
  float r, p; attitude_get_level_offset(r, p);
  snprintf(buffer, bufferSize, "%.3f", r);
}
void setLevelPitch(const char* value) {
  float v;
  if (!read_setting_float("level_pitch", value,
                          -LEVEL_OFFSET_LIMIT_DEG, LEVEL_OFFSET_LIMIT_DEG, &v)) return;
  float r, p;
  attitude_get_level_offset(r, p);
  attitude_set_level_offset(r, v);
}

// 較正時に申告するピッチ角（IMU/ESKF 画面の SET PITCH 行の値）。
// 本番プラットホームは -3.5 度など決まった値を使うので、
// 毎回選び直さずに済むよう保存する。
void setPitchTarget(const char* value) {
  float v;
  if (!read_setting_float("pitch_target", value,
                          PITCH_TARGET_MIN_DEG, PITCH_TARGET_MAX_DEG, &v)) return;
  attitude_set_pitch_target(v);
}

// APPLY 時に申告するロール角（通常 0）
void setRollTarget(const char* value) {
  float v;
  if (!read_setting_float("roll_target", value,
                          ROLL_TARGET_MIN_DEG, ROLL_TARGET_MAX_DEG, &v)) return;
  attitude_set_roll_target(v);
}
void getRollTarget(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.1f", attitude_get_roll_target());
}

// マウントから外されたまま APPLY されていない状態。
// 充電のために電源を切っても保持したいので SD に残す。
void setNeedsApply(const char* value) { attitude_set_needs_apply(atoi(value) != 0); }
// 自動ロールトリムの累積補正量。取り付けのズレは電源を切っても変わらないので保存する。
// ただし needs_apply が立っている（マウントから外した）場合は
// attitude_finish_settings_load() が読み込み後に捨てる。
void setRollTrim(const char* value) {
  float v;
  if (!read_setting_float("roll_trim", value,
                          -ROLL_TRIM_LIMIT_DEG, ROLL_TRIM_LIMIT_DEG, &v)) return;
  attitude_set_roll_trim_deg(v);
}
// AUTO10K の折返しフェーズ。飛行中に再起動しても復路のナビ方位が 180 度逆に
// ならないよう保存する（距離だけでは往路と復路を区別できないため）。
// 保存されるのは実飛行の遷移だけで、リプレイ再生中の遷移は書き込まれない。
// ※ "INTO" 以外はすべて AUTO10K_AWAY に正規化されるため範囲外値は混入しない。
void setAuto10kStatus(const char* value) {
  const int st = strcmp(value, "INTO") == 0 ? AUTO10K_INTO : AUTO10K_AWAY;
  if (s_a10k_loading) s_a10k_loaded = st;   // settings.txt から。読み終えてから finish_auto10k_load() が決める
  else restore_auto10k_status(st);          // Re:PONS の本体設定から
}
void getAuto10kStatus(char* buffer, size_t bufferSize) {
  strncpy(buffer, get_auto10k_status_flight() == AUTO10K_INTO ? "INTO" : "AWAY", bufferSize);
  buffer[bufferSize - 1] = '\0';
}
void getRollTrim(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.3f", attitude_get_roll_trim_deg());
}
void getNeedsApply(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%d", attitude_needs_apply() ? 1 : 0);
}

// 最後に APPLY した日（JST の YYYYMMDD、0 = 不明）。
// これを保存する目的は「電源を切っている間にマウントから外された」を拾うこと。
// OFF_MOUNT 判定は ESKF が回っている間しか働かないので、電源 OFF 中の取り外しは
// needs_apply には現れない。日付だけは残しておけば、次の起動で日をまたいだと分かる。
// 値の妥当性検査は attitude_set_calib_date() 側で行う（壊れた設定ファイル対策）。
void setCalibDate(const char* value) {
  attitude_set_calib_date((uint32_t)strtoul(value, nullptr, 10));
}
void getCalibDate(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%lu", (unsigned long)attitude_get_calib_date());
}

// 最後に APPLY した時刻（JST の HHMM、-1 = 不明。2026-11-27〜）。設定画面の stored offset の下に日付と並べて出すだけ。
// ★ 数字が 1 つも無い値（空など）は不明にする。atoi だと 0 ＝ 00:00 になってしまう。
void setCalibTime(const char* value) {
  char* end = nullptr;
  const long v = strtol(value, &end, 10);
  attitude_set_calib_time((end == value) ? -1 : (int32_t)v);
}
void getCalibTime(char* buffer, size_t bufferSize) {
  const int32_t t = attitude_get_calib_time();
  if (t < 0) snprintf(buffer, bufferSize, "-1");
  else       snprintf(buffer, bufferSize, "%04ld", (long)t);
}

// ---- 対気速度の推定モデル V(θ) = V0 * sqrt(K / (K + θ)) ----
// 機体・重量・重心で変わるので、機体ごとに SD で設定できるようにしてある。
// 既定は settings.h の AIRSPEED_*。範囲外は read_setting_float() が端でクランプし、
// 理由を log.txt に残す（黙って既定へ戻すと、書いたつもりで効いていない状態になる）。
// 読み込み後の実効値は setup_sd() が AIRSPEED MODEL 行としてログに残す。
//
// ★ 範囲は「人力飛行機として明らかにあり得ない値を弾く」ためのもので、
//   細かい調整を妨げない広さにしてある。
//   airspeed_k は 0 に近づけると分母が消えて発散するので下限を離してある。
void setAirspeedV0(const char* value) {
  float v;
  if (read_setting_float("airspeed_v0", value, 3.0f, 20.0f, &v))
    attitude_set_airspeed_v0(v);
}
void getAirspeedV0(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.2f", attitude_get_airspeed_v0());
}
void setAirspeedK(const char* value) {
  float v;
  if (read_setting_float("airspeed_k", value, 3.0f, 60.0f, &v))
    attitude_set_airspeed_k(v);
}
void getAirspeedK(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.2f", attitude_get_airspeed_k());
}
static bool read_airspeed_weight(const char* value, float &kg) {
  return read_setting_float(AIRSPEED_WEIGHT_KEY, value, AIRSPEED_WEIGHT_MIN_KG, AIRSPEED_WEIGHT_MAX_KG, &kg, false);
}
void setAirspeedWeightKg(const char* value) {
  float kg;
  if (read_airspeed_weight(value, kg)) attitude_set_airspeed_weight_kg(kg);
}
void getAirspeedWeightKg(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.2f", attitude_get_airspeed_weight_kg());
}
void setAirspeedMin(const char* value) {
  float v;
  if (read_setting_float("airspeed_min", value, 1.0f, 20.0f, &v))
    attitude_set_airspeed_min(v);
}
void getAirspeedMin(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.2f", attitude_get_airspeed_min());
}
void setAirspeedMax(const char* value) {
  float v;
  if (read_setting_float("airspeed_max", value, 1.0f, 25.0f, &v))
    attitude_set_airspeed_max(v);
}
void getAirspeedMax(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.2f", attitude_get_airspeed_max());
}

// Roll/Pitch/Yaw 機能のマスタースイッチ（IMU/ESKF 画面で切替）
void setRpyFunctions(const char* value) { attitude_set_rpy_enabled(atoi(value) != 0); }
void getRpyFunctions(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%d", attitude_get_rpy_enabled() ? 1 : 0);
}

// 風推定の有効/無効
// ヘッダー右の大きい枠を推定 IAS* にするか（0 = 平均ピッチ、1 = 推定 IAS*。docs/pons_tas.md §4.1）
void setHeaderIas(const char* value) { ias_setting_set(atoi(value) != 0); }
void getHeaderIas(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%d", ias_setting_get() ? 1 : 0);
}

void setWindEstimate(const char* value) { attitude_set_wind_enabled(atoi(value) != 0); }
void getWindEstimate(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%d", attitude_get_wind_enabled() ? 1 : 0);
}

// 直進中のロール自動トリムの有効/無効
void setAutoRollTrim(const char* value) { attitude_set_roll_trim_enabled(atoi(value) != 0); }
void getAutoRollTrim(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%d", attitude_get_roll_trim_enabled() ? 1 : 0);
}
void getPitchTarget(char* buffer, size_t bufferSize) {
  snprintf(buffer, bufferSize, "%.1f", attitude_get_pitch_target());
}
void getLevelPitch(char* buffer, size_t bufferSize) {
  float r, p; attitude_get_level_offset(r, p);
  snprintf(buffer, bufferSize, "%.3f", p);
}

void getDestination(char* buffer, size_t bufferSize) {
  if(bufferSize <= 0)
    return;
  // 目的地が未選択（起動直後は -1）なら配列外アクセスになるため空文字列を返す
  if(currentdestination < 0 || currentdestination >= destinations_count){
    buffer[0] = '\0';
    return;
  }
  strncpy(buffer, extradestinations[currentdestination].name, bufferSize);
  buffer[bufferSize - 1] = '\0';
}


// 現在 Core1 が実行中のタスクが指定タイプかを確認する（Core0 から呼ばれる）。
// currentTask は dequeueTask() が mutex 内で丸ごと上書きするため、読む側も mutex で揃える。
bool isTaskRunning(int taskType) {
  mutex_enter_blocking(&taskQueueMutex);
  bool running = (currentTask.type == taskType);
  mutex_exit(&taskQueueMutex);
  return running;
}

// Core1 がタスクを処理し終えたことを記録する（mutex 内で書くことで isTaskRunning() と整合させる）
void clearCurrentTask() {
  mutex_enter_blocking(&taskQueueMutex);
  currentTask.type = TASK_NONE;
  mutex_exit(&taskQueueMutex);
}

// キュー内に指定タイプのタスクが存在するかを確認する（head〜tail を線形探索）。
// ループ内で return せず found に受けてから抜ける（mutex の解放漏れを防ぐため）。
bool isTaskInQueue(int taskType){
    bool found = false;
    mutex_enter_blocking(&taskQueueMutex);
    int current = taskQueue.head;
    while (current != taskQueue.tail) {
        if (taskQueue.tasks[current].type == taskType) {
            found = true;
            break;
        }
        current = (current + 1) % TASK_QUEUE_SIZE;
    }
    mutex_exit(&taskQueueMutex);
    return found;
}

// ============================================================
// タスク生成ファクトリ関数（create〜Task）
//
// 各タスクは Task 構造体として表現され、
// type フィールドで種別を識別し、union のフィールドで引数を渡す。
// Core0 がこれらを呼んで enqueueTask() に渡し、Core1 がデキューして実行する。
// ============================================================

// 設定ファイル保存タスクを生成する
Task createSaveSettingTask(){
  Task task;
  task.type = TASK_SAVE_SETTINGS;
  return task;
}


// テキストをログファイルに書き込むタスクを生成する
Task createLogSdTask(const char* logText) {
  Task task;
  task.type = TASK_LOG_SD;
  task.logText = logText;
  return task;
}

// printf 形式のフォーマット文字列でログタスクを生成する（可変引数対応）
Task createLogSdfTask(const char* format, ...) {
  Task task;
  task.type = TASK_LOG_SDF;
  va_list args;
  va_start(args, format);
  vsnprintf(task.logSdfArgs.buffer, sizeof(task.logSdfArgs.buffer), format, args);
  va_end(args);
  task.logSdfArgs.format = "%s";
  return task;
}


// 無線で受信した 1 フレームを received/ へ書き出すタスクを生成する。
// 自機のフライト CSV とは**別のファイル・別のハンドル**にしてある。
//
// ★ 「received/ には無線で得た情報だけ」という原則の**唯一の例外**として、
//   受信した瞬間のボート自身の位置（own_lat/own_lon）と機体までの距離（dist_m）を
//   同じ行に入れる。RSSI と距離が 1 行に揃っていないと「距離 vs RSSI」が引けず、
//   別ファイルに分けると seq で突き合わせる手間が増えるため。
//   リプレイは列名で解釈するので、列が増えても既存の再生は壊れない。
Task createSaveRxCsvTask(const LinkTelem* t, int rssi, uint16_t age_ms, uint8_t slot) {
  Task task;
  task.type = TASK_SAVE_RXCSV;
  task.saveCsvArgs.slot = slot;
  task.saveCsvArgs.latitude      = t->lat_1e7 / 1e7;
  task.saveCsvArgs.longitude     = t->lon_1e7 / 1e7;
  task.saveCsvArgs.gs            = t->gs_cms / 100.0f;
  task.saveCsvArgs.ttrack        = (int)(t->track_cdeg / 100);
  task.saveCsvArgs.gnss_altitude = t->gnss_alt_dm / 10.0f;
  task.saveCsvArgs.kf_altitude   = t->kf_alt_dm / 10.0f;
  task.saveCsvArgs.kf_vspeed     = t->kf_vs_cms / 100.0f;
  task.saveCsvArgs.pressure      = t->press_dpa / 10.0f;
  // ★ 無線では電圧ではなく送信機の電池の表示（残量 %）が届く（2026-11-23〜。lora_link/link_proto.h の LINK_BATT_*）。
  //   電池で動いているときだけ、% の目盛りの真ん中の電圧に戻して書く（リプレイの battery_percent() で同じ % が出る）。
  //   本当の電圧ではない（7.5mV 刻み、3.40〜4.15V の外は端に張り付く。本当の電圧は送信機自身の飛行 CSV にある）。
  //   充電中・SW OFF のまま USB・まだ分からないときは空欄（csv_write_common）。
  {
    int pct = 0;
    task.saveCsvArgs.voltage = (link_batt_decode(t->batt, pct) == LINK_BATT_K_BATTERY)
        ? (float)(BAT_ZERO_VOLTAGE + (pct + 0.5) * (BAT_FULL_VOLTAGE - BAT_ZERO_VOLTAGE) / 100.0)
        : NAN;
  }
  task.saveCsvArgs.numsat        = t->numsat;
  // 電波の回転枠 0 の日付と時は GNSS の UTC そのまま（link.cpp の link_push_telemetry）。
  // 飛行 CSV（data/）やリプレイ（apply_replay_row() が JST→UTC に戻す）と同じ JST に揃えてから書く。
  // まだ回転枠 0 を受けていない間（year == 0）は 0 のまま残し、saveRxCSV() 側で書かずに待つ。
  int y = t->year, mo = t->month, d = t->day, h = t->hour;
  if (y != 0 && mo >= 1 && mo <= 12 && d >= 1 && d <= 31 && h < 24) {
    utcToJst(&y, &mo, &d, &h);
  }
  task.saveCsvArgs.year   = y;   task.saveCsvArgs.month  = mo;
  task.saveCsvArgs.day    = d;   task.saveCsvArgs.hour   = h;
  task.saveCsvArgs.minute = t->minute; task.saveCsvArgs.second = t->second;
  task.saveCsvArgs.centisecond = t->centi;
  // ボート自身の位置と機体までの距離。測位できていなければ空欄で書く。
  {
    double olat, olon, ogs, otrk;
    task.saveCsvArgs.own_valid = gnss_get_own_fix(olat, olon, ogs, otrk);
    if (task.saveCsvArgs.own_valid) {
      task.saveCsvArgs.own_lat = (float)olat;
      task.saveCsvArgs.own_lon = (float)olon;
      // 機体側の位置が無効（未測位）なら距離も意味が無いので出さない。
      if (t->fixflags & 0x01) {
        task.saveCsvArgs.dist_m = (float)(calculateDistanceKm(
            olat, olon, t->lat_1e7 / 1e7, t->lon_1e7 / 1e7) * 1000.0);
      } else {
        task.saveCsvArgs.dist_m = NAN;
      }
    } else {
      task.saveCsvArgs.own_lat = task.saveCsvArgs.own_lon = NAN;
      task.saveCsvArgs.dist_m  = NAN;
    }
  }
  task.saveCsvArgs.rssi   = rssi;
  task.saveCsvArgs.seq    = t->seq;
  task.saveCsvArgs.age_ms = age_ms;

  // ★ 姿勢・風も残す。**機体の SD が死んだとき、ここが唯一の記録になる**
  //   （status の LINK_ST_SD_ERROR はまさにその状態を知らせるためにある）。
  //   入っていない項目は書き出し側で空欄にするので、ここでは have をそのまま運ぶ。
  task.saveCsvArgs.have      = t->have;
  task.saveCsvArgs.roll      = t->roll_cdeg      * 0.01f;
  task.saveCsvArgs.pitch     = t->pitch_cdeg     * 0.01f;
  // ヨーは 0〜359.99°（飛行 CSV と同じ）。LINK_PROTO_VER 8 までは ±180° で書いていて、Re:PONS の計器に「-30°」のように出ていた
  task.saveCsvArgs.yaw       = t->yaw_cdeg       * 0.01f;
  task.saveCsvArgs.pitch_avg = t->pitch_avg_cdeg * 0.01f;
  task.saveCsvArgs.alpha_avg = t->alpha_avg_cdeg * 0.01f;
  task.saveCsvArgs.roll_trim = t->roll_trim_cdeg * 0.01f;
  task.saveCsvArgs.yaw_acc95 = (float)t->yaw_acc95_deg;
  task.saveCsvArgs.wind_mps  = t->wind_dmps      * 0.1f;
  task.saveCsvArgs.wind_dir  = t->wind_dir_cdeg  * 0.01f;
  task.saveCsvArgs.ias       = t->ias_dmps * 0.1f;
  task.saveCsvArgs.hdr       = (uint8_t)ias_header();
  // 機体の sAcc。受けるまでと途切れたあとは LINK_SACC_NONE（link_wire2.h）→ 空欄
  task.saveCsvArgs.sacc      = (t->sacc_cms != LINK_SACC_NONE) ? t->sacc_cms * 0.01f : NAN;
  return task;
}

// 1 フレーム分の GNSS データを CSV ログに書き込むタスクを生成する
// ※ own_* / dist_m は received/ 専用。ここでは使わないが、未初期化のまま
//   残さないよう明示的に潰しておく（同じ共用体を使い回すため）。
Task createSaveCsvTask(float latitude, float longitude, float gs, int ttrack, float gnss_altitude, float kf_altitude, float kf_vspeed, float pressure, float voltage, int numsat, int year, int month, int day, int hour, int minute, int second, int centisecond) {
  Task task;
  task.type = TASK_SAVE_CSV;
  task.saveCsvArgs.latitude = latitude;
  task.saveCsvArgs.longitude = longitude;
  task.saveCsvArgs.gs = gs;
  task.saveCsvArgs.ttrack = ttrack;
  task.saveCsvArgs.gnss_altitude = gnss_altitude;
  task.saveCsvArgs.kf_altitude = kf_altitude;
  task.saveCsvArgs.kf_vspeed  = kf_vspeed;
  task.saveCsvArgs.pressure = pressure;
  task.saveCsvArgs.voltage = voltage;
  task.saveCsvArgs.numsat = numsat;
  task.saveCsvArgs.year = year;
  task.saveCsvArgs.month = month;
  task.saveCsvArgs.day = day;
  task.saveCsvArgs.hour = hour;
  task.saveCsvArgs.minute = minute;
  task.saveCsvArgs.second = second;
  task.saveCsvArgs.centisecond = centisecond;
  // 照度とバックライトは引数で回さず、ここ（Core0）で読む。呼び出し元は 1 か所だけ。
  task.saveCsvArgs.lux    = backlight_get_lux();
  task.saveCsvArgs.bl_pct = (int8_t)backlight_get_duty_pct();

  // ★ 姿勢・風も飛行 CSV に直接書く（生 IMU ログ imuraw/ の導入に伴い、
  //   5Hz の別ファイル imu_replaydata/ を廃して飛行 CSV 1 本に統合）。
  //   未収束の間は have ビットを立てず、書き出し側で空欄にする。
  uint16_t have = 0;
  task.saveCsvArgs.roll = task.saveCsvArgs.pitch = task.saveCsvArgs.yaw = 0.0f;
  task.saveCsvArgs.pitch_avg = task.saveCsvArgs.roll_trim = task.saveCsvArgs.yaw_acc95 = 0.0f;
  task.saveCsvArgs.wind_mps = task.saveCsvArgs.wind_dir = 0.0f;
  if (!link_mirror_active() && attitude_get_rpy_enabled() && attitude_ready()) {
    attitude_get_euler(task.saveCsvArgs.roll, task.saveCsvArgs.pitch, task.saveCsvArgs.yaw);
    task.saveCsvArgs.yaw_acc95 = attitude_get_yaw_acc95_deg();
    task.saveCsvArgs.roll_trim = attitude_get_roll_trim_deg();
    have |= RHAVE_ATT | RHAVE_ATT_YAW | RHAVE_ATT_TRIM;
    if (attitude_pitch_avg_valid()) {
      task.saveCsvArgs.pitch_avg = attitude_get_pitch_avg_deg();
      have |= RHAVE_ATT_AVG;
    }
    if (attitude_get_wind(task.saveCsvArgs.wind_mps, task.saveCsvArgs.wind_dir)) {
      have |= RHAVE_ATT_WIND;
    }
  }
  // 推定 IAS* は大きい枠の設定にかかわらず書く（あとで Pavg の機体の IAS* も見られるように）。
  // hdr は大きい枠に出していたもの。リプレイはこの 2 列で当時の画面を出す（計算し直さない）。
  task.saveCsvArgs.ias = 0.0f;
  task.saveCsvArgs.alpha_avg = 0.0f;
  task.saveCsvArgs.hdr = (uint8_t)ias_header();
  if (!link_mirror_active()) {
    bool clamped;
    if (ias_local(task.saveCsvArgs.ias, clamped, &task.saveCsvArgs.alpha_avg)) have |= RHAVE_IAS | RHAVE_ALPHA;
  }
  task.saveCsvArgs.have = have;
  return task;
}


Task createPlayMultiToneTask(int freq, int duration, int count,int priority,int min_volume,bool solo_play){
  Task task;
  task.type = TASK_PLAY_MULTITONE;
  task.playMultiToneArgs.freq = freq;
  task.playMultiToneArgs.duration = duration;
  task.playMultiToneArgs.counter = count;
  task.playMultiToneArgs.priority = priority;
  task.playMultiToneArgs.min_volume = min_volume;
  task.playMultiToneArgs.solo_play = solo_play;
  return task;
}

Task createStopWavTask(int excl_group){
  Task task;
  task.type = TASK_STOP_WAV;
  task.playWavArgs.wavfilename = nullptr;
  task.playWavArgs.priority = 0;
  task.playWavArgs.min_volume = 0;
  task.playWavArgs.excl_group = excl_group;
  return task;
}

Task createPlayWavTask(const char* filename, int priority, int min_volume, int excl_group){
  Task task;
  task.type = TASK_PLAY_WAV;
  task.playWavArgs.wavfilename = filename;
  task.playWavArgs.priority = priority;
  task.playWavArgs.min_volume = min_volume;
  task.playWavArgs.excl_group = excl_group;
  return task;
}


Task createBrowseSDTask(int page){
  Task task;
  task.type = TASK_BROWSE_SD;
  task.pagenum = page;
  return task;
}


// リプレイ選択画面のファイル一覧取得タスク。
// browse_sd() と違い「ページ番号」ではなく「対象CSVの通し番号の開始位置」を渡す
// （リストの先頭に固定項目が並ぶため、ページ境界と一覧のインデックスがずれる）。
Task createBrowseReplayTask(int start_index){
  Task task;
  task.type = TASK_BROWSE_REPLAY;
  task.pagenum = start_index;
  return task;
}


Task createLoadReplayTask(){
  Task task;
  task.type = TASK_LOAD_REPLAY;
  return task;
}

Task createInitReplayTask(){
  Task task;
  task.type = TASK_INIT_REPLAY;
  return task;
}


// キュー内の指定タイプのタスクを全て除去する（重複防止用）。
// in-place 削除: read ポインタで走査し、対象でない要素だけ write 位置に詰める。
// ★ max_priority は **これ以下の優先度のものだけ消す** という上限。
//   種別だけで消すと、音量確認音（優先度 1）がコース逸脱警報や Auto10km の
//   折返しチャイム（優先度 2/3）まで巻き添えで消してしまう。
//   0.965 で警報が画面によらず鳴るようになったので、設定画面で音量をいじっている
//   最中に警報が来る組み合わせが現実に起こる。
//   既定の INT_MAX は従来どおり「種別が同じなら全部消す」。
void removeDuplicateTask(TaskType type, int max_priority) {
    mutex_enter_blocking(&taskQueueMutex);

    if (taskQueue.head == taskQueue.tail) {
        mutex_exit(&taskQueueMutex);
        return;  // キューが空
    }

    int read = taskQueue.head;
    int write = taskQueue.head;

    while (read != taskQueue.tail) {
        // 消す条件を組み立てる。★ 優先度は共用体の中にあるので、**種別が一致した
        //   ときだけ読むこと。**先に読むと別種別のタスクの別のメンバを読むことになる。
        bool remove = (taskQueue.tasks[read].type == type);
        if (remove && type == TASK_PLAY_MULTITONE) {
            remove = (taskQueue.tasks[read].playMultiToneArgs.priority <= max_priority);
        }
        if (!remove) {
            if (write != read) {
                taskQueue.tasks[write] = taskQueue.tasks[read];
            }
            write = (write + 1) % TASK_QUEUE_SIZE;
        }
        read = (read + 1) % TASK_QUEUE_SIZE;
    }

    taskQueue.tail = write;  // 新しい末尾位置（削除後）
    mutex_exit(&taskQueueMutex);
}

// キュー内の同種タスクを削除してから追加する。
// 以前は地図画像ロードの中断処理も担っていたが、
// ベクタ地図への移行で地図画像ロードが無くなったため、重複排除だけが残っている。
bool enqueueTaskWithAbortCheck(Task newTask) {
  // 自分と同じか、自分より低い優先度のものだけ消す（上のコメント参照）。
  const int prio = (newTask.type == TASK_PLAY_MULTITONE)
                 ? newTask.playMultiToneArgs.priority : INT_MAX;
  removeDuplicateTask(newTask.type, prio);
  return enqueueTask(newTask);
}

extern volatile bool userled_forced_on;  // GPS_TFT_map.ino で定義

// タスクをリングバッファに追加する（ミューテックス保護）。
// バッファが満杯の場合は追加せずにスキップする（タスクロスト）。
// タスクロスト時は USERLED_PIN を永続点灯してエラーを通知する。
//
// 戻り値: キューに入れられたら true、満杯で捨てたら false。
// ※ 捨てられたタスクは二度と実行されない。後始末が必要な呼び出し側
//   （生 IMU ログのバッファ解放など）は必ず戻り値を確認すること。
// PC へ送っている間（PONS:GET・一覧）にキューが満杯で捨てたタスクの数。送り終えたら log.txt に 1 行残す（xfer_log_dropped）
static volatile uint32_t s_xfer_dropped = 0;

bool enqueueTask(Task task) {
  bool queued = false;
  mutex_enter_blocking(&taskQueueMutex);
  int nextTail = (taskQueue.tail + 1) % TASK_QUEUE_SIZE;
  if (nextTail != taskQueue.head) {  // キューに空きがある場合だけ追加
    taskQueue.tasks[taskQueue.tail] = task;
    taskQueue.tail = nextTail;
    queued = true;
  } else if (currentTask.type == TASK_SERIAL_GET || currentTask.type == TASK_SERIAL_LIST ||
             currentTask.type == TASK_SERIAL_SETTINGS_GET ||
             currentTask.type == TASK_SERIAL_SETTINGS_SET ||
             currentTask.type == TASK_SERIAL_SETTINGS_SAVE) {
    // ★ PC へ送っている間は USB へ何も書かない（2026-11-15〜）。数百 MB の生 IMU ログは送るのに何分もかかり、その間 Core1 は
    //   キューを消費しないので、Core0 が毎分積む log.txt の行だけで満杯になる。ここで下の 1 行を USB へ書くと
    //   **ファイルの中身に混ざって PC 側の CRC が合わなくなる**（300MB の転送で実際に起きたと見ている）。
    //   送っている間に溢れるのは仕組みの上で当たり前なので LED も点けず、数だけ数えて送り終えたら log.txt に残す。
    s_xfer_dropped++;
  } else {
    userled_forced_on = true;         // 永続点灯フラグを立てる（loop_userled がフラッシュで消さないよう保護）
    digitalWrite(USERLED_PIN, HIGH);  // キュー満杯によるタスクロスト → LED 永続点灯
    // ※ mutex 保持中のため enqueueTask() の再帰呼び出し不可。Serial 出力のみ。
    Serial.println("ERR: task queue full, task dropped");
  }
  mutex_exit(&taskQueueMutex);
  return queued;
}

// タスクをリングバッファから取り出す（ミューテックス保護）。
// 取り出せた場合は *task に格納して true を返す、空なら false を返す。
bool dequeueTask(Task* task) {
  bool success = false;
  mutex_enter_blocking(&taskQueueMutex);
  if (taskQueue.head != taskQueue.tail) {  // キューが空でない
    *task = taskQueue.tasks[taskQueue.head];
    taskQueue.head = (taskQueue.head + 1) % TASK_QUEUE_SIZE;
    success = true;
  }
  mutex_exit(&taskQueueMutex);
  return success;
}

// mapdata.csv の 1 行を解析して extramaps[] に追加する。
// CSV 形式: "ポリゴン名,頂点数,lon1,lat1,lon2,lat2,..."
void process_mapcsv_line(String line) {
  int index = 0;
  int commaIndex = line.indexOf(',');
  String name = line.substring(index, commaIndex);
  index = commaIndex + 1;

  commaIndex = line.indexOf(',', index);
  int size = line.substring(index, commaIndex).toInt();
  index = commaIndex + 1;

  // 頂点数は CSV の値をそのまま使うため、確保前に必ず妥当性を確認する。
  // 座標 1 組は最短でも "0,0," の 4 文字を要するので、行の長さから上限を求められる。
  // これを怠ると壊れた mapdata.csv（巨大な値・負の値）で new が失敗し、
  // -fno-exceptions ビルドでは throw ではなく abort() して起動不能になる。
  if (size <= 0 || size > (int)(line.length() / 4)) {
    DEBUGW_P(20260806, "ERR mapcsv invalid size:");
    DEBUGW_PLN(20260806, size);
    return;
  }

  // Allocate memory for the coordinates
  double (*cords)[2] = new double[size][2];
  if (cords == nullptr) {  // nothrow 版 new の場合に備える
    return;
  }

  // ★ 経度のあとのカンマは**最後の頂点でも**要る（無いのは最後の緯度のあとだけ）。2026-11-10 までは最後の
  //   頂点で確かめておらず、欠けていると index が 0 に戻って**行頭のポリゴン名を緯度として読み**、緯度 0 の
  //   頂点（地図に赤道まで伸びる線）ができた。途中で切れた行（"...,lon3," で終わる）の空の緯度も 0 になるので弾く。
  for (int i = 0; i < size; i++) {
    commaIndex = line.indexOf(',', index);
    if (commaIndex == -1 || commaIndex == index) {
      delete[] cords;
      return;
    }
    cords[i][0] = line.substring(index, commaIndex).toDouble();
    index = commaIndex + 1;
    commaIndex = line.indexOf(',', index);
    if (commaIndex == -1 && i < size - 1) {
      delete[] cords;
      return;
    }
    String lat = (commaIndex == -1) ? line.substring(index) : line.substring(index, commaIndex);
    lat.trim();
    if (lat.length() == 0) {
      delete[] cords;
      return;
    }
    cords[i][1] = lat.toDouble();
    index = commaIndex + 1;
  }

  extramaps[mapdata_count].id = current_id++;
  extramaps[mapdata_count].name = pons_strdup(name.c_str()); // Duplicate string to allocate memory
  extramaps[mapdata_count].size = size;
  extramaps[mapdata_count].cords = cords;
  mapdata_count++;
}


// destinations.csv の 1 行を解析して extradestinations[] に追加する。
// CSV 形式: "目的地名,緯度,経度"（1 行 1 地点）。ヘッダ行は無い。
//
// ★ **壊れた行は必ずここで捨てる。**
//   以前は頂点数を size=1 に固定したまま、ガード条件だけ複数頂点用の
//   (i < size - 1) が残っていた。size=1 では i < 0 なので**ガードが一度も成立せず**、
//   コンマの無い行が「名前＝行全体・座標 (0,0)」の目的地として登録されていた。
//   （Arduino の String::substring() は引数が unsigned なので、-1 を渡すと
//     エラーではなく行全体が返る。だから誰も気づかないまま通っていた。）
//   これを選ぶと誘導がギニア湾を指し、目的地が遠すぎる警告が鳴り続ける。
//   判定基準は override_pilon_coordinate.csv と揃えてある。
//
// ★ **すでにある目的地と同じ名前（大文字・小文字は区別しない）の行は足さない**。内蔵と上の行が先に勝つ
//   （同じ名前が 2 つあると、settings.txt の destination は名前で探すので先の方しか選べない）。
//
// 戻り値: DESTCSV_ADDED（登録した）/ DESTCSV_BAD（形が違う・座標がおかしい）/ DESTCSV_SAME_NAME（同じ名前がある）
//         呼び出し側が件数を数えてログに残す
enum { DESTCSV_ADDED = 0, DESTCSV_BAD = 1, DESTCSV_SAME_NAME = 2 };
static int find_destination_by_name_ci(const char* name) {
  for (int i = 0; i < destinations_count; i++)
    if (extradestinations[i].name && strcasecmp(extradestinations[i].name, name) == 0) return i;
  return -1;
}
static int process_destinationcsv_line(String line) {
  // --- 3 列そろっているか ---
  const int c1 = line.indexOf(',');
  if (c1 <= 0) return DESTCSV_BAD;              // コンマが無い / 名前が空
  const int c2 = line.indexOf(',', c1 + 1);
  if (c2 < 0) return DESTCSV_BAD;               // 経度が無い

  String name = line.substring(0, c1);
  String slat = line.substring(c1 + 1, c2);
  String slon = line.substring(c2 + 1);
  name.trim(); slat.trim(); slon.trim();
  if (name.length() == 0 || slat.length() == 0 || slon.length() == 0) return DESTCSV_BAD;

  // --- 明らかな打ち間違いを弾く ---
  const double lat = slat.toDouble();
  const double lon = slon.toDouble();
  if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return DESTCSV_BAD;
  if (lat == 0.0 && lon == 0.0) return DESTCSV_BAD;   // toDouble() は数値でない文字列でも 0 を返す

  // --- 同じ名前（内蔵・上の行）があれば足さない ---
  const int same = find_destination_by_name_ci(name.c_str());
  if (same >= 0) {
    log_sdf("DESTINATIONS: skip %s (same name as %s %s)", name.c_str(),
            same < NUM_BUILTIN_DESTINATIONS ? "FLASH" : "an earlier line", extradestinations[same].name);
    return DESTCSV_SAME_NAME;
  }

  // 目的地は 1 点だけ持つ。cords[0][0]=緯度 / cords[0][1]=経度
  //（地図ポリゴンの create_static_mapdata() とは順序が逆なので注意）
  double (*cords)[2] = new double[1][2];
  if (cords == nullptr) return DESTCSV_BAD;     // nothrow 版 new の場合に備える
  cords[0][0] = lat;
  cords[0][1] = lon;

  extradestinations[destinations_count].id = current_id++;
  extradestinations[destinations_count].name = pons_strdup(name.c_str());
  extradestinations[destinations_count].size = 1;
  extradestinations[destinations_count].cords = cords;
  destinations_count++;
  return DESTCSV_ADDED;
}

// SD カードの mapdata.csv から地図ポリゴンを読み込み extramaps[] に格納する。
// メモリリーク防止のため 1 回だけ実行する（mapdatainitialized フラグで管理）。
bool mapdatainitialized = false;
void init_mapdata() {
  if(mapdatainitialized){
    DEBUG_PLN(20241006,"Map already initialized.");
    return; // 2 回目以降はスキップ（重複ロードによるメモリリークを防ぐ）
  }
  FsFile myFile = SD.open("mapdata.csv");
  if (!myFile) {
    return;
  }
  while (myFile.available() && mapdata_count < MAX_MAPDATAS) {
    String line = myFile.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) {
      process_mapcsv_line(line);
    }
  }
  myFile.close();
  mapdatainitialized = true;
}


// SD カードの destinations.csv から目的地を読み込み extradestinations[] に追加する。
// init_destinations() で固定目的地を登録した後に呼ぶことで、SD 側の追加目的地を上書きせず後ろに追加できる。
// ===== パイロン座標の上書き（override_pilon_coordinate.csv）=====
// パイロンの座標は毎年変わり得るが、大会直前にファームウェアを再ビルドするのは難しい。
// SD のトップに override_pilon_coordinate.csv があれば、起動時にその値で上書きする。
//
//   # で始まる行と空行は無視
//   NAME,緯度,経度   の 1 行 1 地点。書かれた地点だけが上書きされる。
//   NAME: PLATHOME / N_PILON / S_PILON / PILON_1KM / TAKESHIMA
//
// 上書きは navdata.cpp の実行時変数に対して行う。目的地リスト・地図上のアイコン・
// 基準線がすべてこの変数を見るので、1 か所直せば全部が一致して変わる。
// ※ Auto 10km の折り返し判定は「選択中の目的地からの距離」で行うので、
//   パイロン座標ではなく PLATHOME の座標が効く。
static bool apply_pilon_override(const char* name, double lat, double lon) {
  // 明らかな打ち間違いを弾く。ここを通ると誘導が丸ごと狂うため。
  if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return false;
  if (lat == 0.0 && lon == 0.0) return false;
  if      (!strcmp(name, "PLATHOME"))  { pla_lat = lat;         pla_lon = lon; }
  else if (!strcmp(name, "N_PILON"))   { pilon_north_lat = lat; pilon_north_lon = lon; }
  else if (!strcmp(name, "S_PILON"))   { pilon_south_lat = lat; pilon_south_lon = lon; }
  else if (!strcmp(name, "PILON_1KM")) { pilon_1km_lat = lat;   pilon_1km_lon = lon; }
  else if (!strcmp(name, "TAKESHIMA")) { takeshima_lat_v = lat; takeshima_lon_v = lon; }
  else return false;
  log_sdf("PILON OVERRIDE %s %.6f %.6f", name, lat, lon);
  return true;
}

// 意図して直さない（2026-11-14 の監査）: 誤検出: 上書きは 1 行に緯度・経度の両方を書く形（name,lat,lon）で、片方だけの上書きは起きない
#define PILON_OVERRIDE_FILE     "override_pilon_coordinate.csv"
#define PILON_OVERRIDE_TMP_FILE "override_pilon_coordinate.tmp"
void load_pilon_override(){
  // Re:PONS からの保存の途中（古いのを消して名前を変える前）で切れていたら、書き切った tmp を戻す（save_pilon_override_file() の ★）
  if (!SD.exists(PILON_OVERRIDE_FILE) && SD.exists(PILON_OVERRIDE_TMP_FILE)) {
    const bool r = SD.rename(PILON_OVERRIDE_TMP_FILE, PILON_OVERRIDE_FILE);
    log_sdf("override_pilon_coordinate.csv missing, restored from .tmp: %s", r ? "ok" : "FAILED");
  }
  FsFile f = SD.open(PILON_OVERRIDE_FILE);
  if (!f) return;
  int applied = 0, rejected = 0;
  char line[80];
  while (f.fgets(line, sizeof(line)) > 0) {
    char* p = line;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '#' || *p == '\r' || *p == '\n' || *p == '\0') continue;
    char name[16];
    double lat = 0.0, lon = 0.0;
    // カンマの前後の空白は許す（"%lf" は前の空白を飛ばし、" ," がカンマの前の空白を飛ばす。手で書いたファイル向け。2026-11-23）
    if (sscanf(p, "%15[^,],%lf ,%lf", name, &lat, &lon) != 3) { rejected++; continue; }
    // 名前の末尾の空白を落とす
    for (int i = (int)strlen(name) - 1; i >= 0 && (name[i]==' '||name[i]=='\t'); i--) name[i] = '\0';
    if (apply_pilon_override(name, lat, lon)) applied++;
    else rejected++;
  }
  f.close();
  if (applied > 0) pilon_override_loaded = true;
  log_sdf("PILON OVERRIDE: %d applied, %d ignored", applied, rejected);
}

// ===== Re:PONS からのパイロン座標の変更（2026-11-23〜）=====
// 本体設定の画面（PONS:SETTINGS_GET / SET / SAVE）に、地点ごとに 1 項目 `pilon.<NAME>`（値は "緯度,経度"）として載せる。
//   GET  : 値は「次の起動で使う座標」＝ override_pilon_coordinate.csv にあればその値、無ければ既定（navdata.h）。
//          in_file は override_pilon_coordinate.csv に書いてあるか。あわせて PONS:PILON_INFO で既定と「いま使っている座標」を送る。
//   SET  : 決めておくだけ（s_pilon_stage）。既定と同じ座標は「上書きを消す」とみなす。
//   SAVE : settings.txt のあと override_pilon_coordinate.csv を書き直す（tmp に書いてから入れ替える）。上書きが 1 つも無ければ消す。
// ★ **反映は次の起動から。** いま使っている座標（pla_lat など）と目的地の一覧（extradestinations[]）は Core0 が描画とナビから
//   読み続けていて、double の書き換えは 1 命令で終わらないので途中の値を読まれうる。また目的地の照合（dest_id）は座標から作るので、
//   飛行中に変わると無線の受信機と合わなくなる。地上で直して再起動する運用にする（Re:PONS が再起動を促す）。
static const char* const PILON_NAMES[] = { "PLATHOME", "N_PILON", "S_PILON", "PILON_1KM", "TAKESHIMA" };
static const double PILON_DEFAULTS[][2] = {
  { PLA_LAT, PLA_LON }, { PILON_NORTH_LAT, PILON_NORTH_LON }, { PILON_SOUTH_LAT, PILON_SOUTH_LON },
  { PILON_1KM_LAT, PILON_1KM_LON }, { TAKESHIMA_LAT, TAKESHIMA_LON } };
static const int PILON_N = (int)(sizeof(PILON_NAMES) / sizeof(PILON_NAMES[0]));
struct PilonEnt { bool has; double lat, lon; };
static PilonEnt s_pilon_stage[5];     // SET で決めた値（has=false は「上書きを消す」）
static bool     s_pilon_staged[5];    // SET を受けた地点
static_assert(sizeof(PILON_DEFAULTS) / sizeof(PILON_DEFAULTS[0]) == 5, "PILON_NAMES と数をそろえる");

static int pilon_index(const char* name) {
  for (int i = 0; i < PILON_N; i++) if (!strcmp(name, PILON_NAMES[i])) return i;
  return -1;
}
// いま使っている座標（navdata.cpp の実行時変数）
static void pilon_runtime(int i, double& lat, double& lon) {
  switch (i) {
    case 0:  lat = pla_lat;         lon = pla_lon;         break;
    case 1:  lat = pilon_north_lat; lon = pilon_north_lon; break;
    case 2:  lat = pilon_south_lat; lon = pilon_south_lon; break;
    case 3:  lat = pilon_1km_lat;   lon = pilon_1km_lon;   break;
    default: lat = takeshima_lat_v; lon = takeshima_lon_v; break;
  }
}
static bool pilon_coord_ok(double lat, double lon) {   // apply_pilon_override() と同じ判定
  if (!isfinite(lat) || !isfinite(lon)) return false;
  if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return false;
  return !(lat == 0.0 && lon == 0.0);
}
// override_pilon_coordinate.csv の中身（地点ごと）。書式は load_pilon_override() と同じ読み方
// ★ 本体が無くて .tmp だけが残っていれば .tmp を読む（入れ替えの途中で失敗したとき。次の起動で load_pilon_override() が
//   .tmp を戻して使うので、Re:PONS に見せる「次の起動で使う座標」もそれに合わせる）
static void read_pilon_override_file(PilonEnt out[5]) {
  for (int i = 0; i < PILON_N; i++) out[i] = { false, 0.0, 0.0 };
  FsFile f = SD.open(PILON_OVERRIDE_FILE);
  if (!f && !SD.exists(PILON_OVERRIDE_FILE)) f = SD.open(PILON_OVERRIDE_TMP_FILE);
  if (!f) return;
  char line[80];
  while (f.fgets(line, sizeof(line)) > 0) {
    char* p = line;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '#' || *p == '\r' || *p == '\n' || *p == '\0') continue;
    char name[16];
    double lat = 0.0, lon = 0.0;
    if (sscanf(p, "%15[^,],%lf ,%lf", name, &lat, &lon) != 3) continue;
    for (int k = (int)strlen(name) - 1; k >= 0 && (name[k]==' '||name[k]=='\t'); k--) name[k] = '\0';
    const int i = pilon_index(name);
    if (i >= 0 && pilon_coord_ok(lat, lon)) out[i] = { true, lat, lon };
  }
  f.close();
}

// PONS:SETTINGS_GET の続き。各地点の「次の起動で使う座標」と、既定・いま使っている座標を送る（serial_send_settings から）
static void serial_send_pilon_settings() {
  PilonEnt file[5];
  read_pilon_override_file(file);
  for (int i = 0; i < PILON_N; i++) {
    s_pilon_staged[i] = false;      // 取り直したら決めかけは捨てる（Re:PONS は SET を続けて送ってから SAVE する）
    const double lat = file[i].has ? file[i].lat : PILON_DEFAULTS[i][0];
    const double lon = file[i].has ? file[i].lon : PILON_DEFAULTS[i][1];
    Serial.printf("PONS:SETTING,pilon.%s,%.6f,%.6f,%d\r\n", PILON_NAMES[i], lat, lon, file[i].has ? 1 : 0);
    double rl, ro;
    pilon_runtime(i, rl, ro);
    Serial.printf("PONS:PILON_INFO,%s,%.6f,%.6f,%.6f,%.6f\r\n", PILON_NAMES[i],
                  PILON_DEFAULTS[i][0], PILON_DEFAULTS[i][1], rl, ro);
  }
}

// PONS:SETTINGS_SET,pilon.<NAME>:<緯度>,<経度>（serial_apply_setting から）。決めておくだけで、書くのは SAVE
static void serial_apply_pilon_setting(const char* key, const char* value) {
  const int i = pilon_index(key + 6);   // "pilon." の後ろ
  double lat = NAN, lon = NAN;
  char tail = '\0';
  if (i < 0) {
    Serial.printf("PONS:SETTINGS_ERR,UNKNOWN_KEY,%s\r\n", key);
    return;
  }
  if (!value || sscanf(value, " %lf , %lf %c", &lat, &lon, &tail) != 2 || !pilon_coord_ok(lat, lon)) {
    Serial.printf("PONS:SETTINGS_ERR,BAD_VALUE,%s\r\n", key);
    return;
  }
  // 既定と同じ（6 桁で一致）なら上書きを消す
  const bool is_default = fabs(lat - PILON_DEFAULTS[i][0]) < 5e-7 && fabs(lon - PILON_DEFAULTS[i][1]) < 5e-7;
  s_pilon_stage[i] = { !is_default, lat, lon };
  s_pilon_staged[i] = true;
  Serial.printf("PONS:SETTINGS_OK,%s,%.6f,%.6f\r\n", key, lat, lon);
  Serial.flush();
}

// PONS:SETTINGS_SAVE の続き。SET を受けた地点があれば override_pilon_coordinate.csv を書き直す。書かなかったときも true
static bool save_pilon_override_file() {
  bool any = false;
  for (int i = 0; i < PILON_N; i++) any |= s_pilon_staged[i];
  if (!any) return true;
  // 前の保存が入れ替えの途中で失敗して .tmp しか無ければ、先に本体の名前へ戻す（下で .tmp を開き直すと前の値が消えるため）
  if (!SD.exists(PILON_OVERRIDE_FILE) && SD.exists(PILON_OVERRIDE_TMP_FILE)) SD.rename(PILON_OVERRIDE_TMP_FILE, PILON_OVERRIDE_FILE);
  PilonEnt ent[5];
  read_pilon_override_file(ent);
  int n = 0;
  for (int i = 0; i < PILON_N; i++) {
    if (s_pilon_staged[i]) {
      if (ent[i].has != s_pilon_stage[i].has || (ent[i].has && (ent[i].lat != s_pilon_stage[i].lat || ent[i].lon != s_pilon_stage[i].lon))) {
        if (s_pilon_stage[i].has)
          log_sdf("PC PILON %s: %s -> %.6f,%.6f (next boot)", PILON_NAMES[i], ent[i].has ? "override" : "default",
                  s_pilon_stage[i].lat, s_pilon_stage[i].lon);
        else
          log_sdf("PC PILON %s: override removed -> default %.6f,%.6f (next boot)", PILON_NAMES[i],
                  PILON_DEFAULTS[i][0], PILON_DEFAULTS[i][1]);
      }
      ent[i] = s_pilon_stage[i];
    }
    n += ent[i].has ? 1 : 0;
  }
  if (n == 0) {
    // 上書きが 1 つも無い → ファイルごと消す（既定 = navdata.h の座標で動く）
    SD.remove(PILON_OVERRIDE_TMP_FILE);
    if (SD.exists(PILON_OVERRIDE_FILE) && !SD.remove(PILON_OVERRIDE_FILE)) {
      log_sd("ERR pilon override save: cannot remove override_pilon_coordinate.csv");
      return false;
    }
    for (int i = 0; i < PILON_N; i++) s_pilon_staged[i] = false;
    return true;
  }
  // ★ tmp に書き切ってから入れ替える（saveSettings() と同じ）。消してから名前を変えるまでの隙に切れたときは、
  //   load_pilon_override() が残った tmp を戻して読む
  FsFile file;
  if (!file.open(PILON_OVERRIDE_TMP_FILE, O_WRONLY | O_CREAT | O_TRUNC)) {
    log_sd("ERR pilon override save: cannot open .tmp");
    return false;
  }
  // ★ 注記は短い ASCII にする。load_pilon_override() は 1 行を 79 バイトまでしか読まないので、長い行（日本語は 1 字 3 バイト）は
  //   切れ端が `#` で始まらない行になって「無視した行」に数えられる（座標は化けないが、ログの ignored が紛らわしい）
  bool ok = file.print("# Saved by Re:PONS. NAME,lat,lon (overrides navdata.h)\n") > 0;
  char line[64];
  for (int i = 0; i < PILON_N; i++) {
    if (!ent[i].has) continue;
    snprintf(line, sizeof(line), "%s,%.6f,%.6f\n", PILON_NAMES[i], ent[i].lat, ent[i].lon);
    ok &= file.print(line) > 0;
  }
  ok &= !file.getWriteError();
  ok &= file.close();
  if (!ok) {
    SD.remove(PILON_OVERRIDE_TMP_FILE);
    log_sd("ERR pilon override save: write failed (old file kept)");
    return false;
  }
  if (SD.exists(PILON_OVERRIDE_FILE) && !SD.remove(PILON_OVERRIDE_FILE)) {
    SD.remove(PILON_OVERRIDE_TMP_FILE);
    log_sd("ERR pilon override save: cannot remove old file");
    return false;
  }
  if (!SD.rename(PILON_OVERRIDE_TMP_FILE, PILON_OVERRIDE_FILE)) {
    log_sd("ERR pilon override save: rename failed (.tmp is kept and read at next boot)");
    return false;
  }
  for (int i = 0; i < PILON_N; i++) s_pilon_staged[i] = false;
  return true;
}

// ===== Re:PONS からの destinations.csv の編集 =====
// 本体設定の PONS:SETTINGS_GET / SET / SAVE に載せる。行の形は docs/pons_webserial_protocol.md §4 (8)。
//   GET  : 内蔵の目的地（PONS:DEST_FLASH）と、destinations.csv の全行（注記も）をそのまま送る。
//   SET  : destcsv.begin → destcsv.line × 行数 → destcsv.end で新しい中身を丸ごと受けておく（行の決まりは src/dest_csv_rules.h）。
//          destcsv.discard で捨てる。Re:PONS は SAVE の直前に必ずどちらかを送る。
//   SAVE : settings.txt・パイロン座標のあと、end まで受けた中身があれば tmp に書いてから destinations.csv と入れ替える（空ならファイルを消す）。
// ★ 反映は次の起動から（extradestinations[] は Core0 が読み続けている。パイロン座標と同じ）。
// ★ 1 行は DESTCSV_LINE_MAX バイトまで（SETTINGS_SET の値 serialSetArgs.value[64] に入る長さ）。
#define DESTCSV_FILE        "destinations.csv"
#define DESTCSV_TMP_FILE    "destinations.tmp"
#define DESTCSV_MAX_ENTRIES (MAX_DESTINATIONS - NUM_BUILTIN_DESTINATIONS)
#define DESTCSV_GET_MAX_LINES 400   // GET で送る行の上限（それより長いファイルは Re:PONS で直させない）
static_assert(DESTCSV_LINE_MAX < sizeof(((Task*)nullptr)->serialSetArgs.value), "destcsv の 1 行が SETTINGS_SET の値に入らない");

static DestCsvStage s_destcsv;   // 受けておいた中身（Core1 だけが触る）

// PONS:SETTINGS_GET の続き（serial_send_settings から）。内蔵の目的地と destinations.csv の中身を送る
static void serial_send_destcsv() {
  s_destcsv.discard();   // 取り直したら、受けておいた中身は捨てる
  for (int i = 0; i < NUM_BUILTIN_DESTINATIONS; i++) {   // 内蔵は init_destinations() が先頭に並べている
    const mapdata& d = extradestinations[i];
    Serial.printf("PONS:DEST_FLASH,%s,%.6f,%.6f\r\n", d.name, d.cords[0][0], d.cords[0][1]);
  }
  if (!good_sd()) {
    Serial.printf("PONS:DESTCSV_INFO,-1,%d,%d,%d\r\n", DESTCSV_MAX_ENTRIES, DESTCSV_LINE_MAX, DESTCSV_NAME_MAX);
    return;
  }
  // 入れ替えの途中で失敗して .tmp だけが残っていれば .tmp を読む（次の起動で load_destinations() が戻す）
  const char* path = SD.exists(DESTCSV_FILE) ? DESTCSV_FILE : SD.exists(DESTCSV_TMP_FILE) ? DESTCSV_TMP_FILE : nullptr;
  FsFile f;
  if (path) f = SD.open(path, FILE_READ);
  // あるのに開けないときは「SD が読めない」とする（「無い」と送ると、Re:PONS の保存で中身が消える）
  const int state = !path ? 0 : f ? 1 : -1;
  Serial.printf("PONS:DESTCSV_INFO,%d,%d,%d,%d\r\n", state, DESTCSV_MAX_ENTRIES, DESTCSV_LINE_MAX, DESTCSV_NAME_MAX);
  if (state < 0) return;
  int lines = 0;
  bool truncated = false;
  if (f) {
    char line[DESTCSV_LINE_MAX + 1];
    int n = 0;
    bool longline = false, pending = false;   // pending: 改行の前に何か読んだ（最後の行に改行が無いときに出す）
    auto emit = [&]() {
      line[n] = '\0';
      if (lines >= DESTCSV_GET_MAX_LINES) truncated = true;
      else {
        Serial.printf(longline ? "PONS:DESTCSV_LONG,%s\r\n" : "PONS:DESTCSV_LINE,%s\r\n", line);
        lines++;
      }
      n = 0; longline = false; pending = false;
    };
    while (f.available() && !truncated) {
      const int c = f.read();
      if (c < 0) break;
      if (c == '\n') { emit(); continue; }
      if (c == '\r') continue;
      pending = true;
      if (c == 0) continue;   // NUL は送れない（行の途中で切れる）ので落とす
      if (n < DESTCSV_LINE_MAX) line[n++] = (char)c;
      else longline = true;
    }
    if (pending && !truncated) emit();
    f.close();
  }
  Serial.printf("PONS:DESTCSV_END,%d,%d\r\n", lines, truncated ? 1 : 0);
}

// PONS:SETTINGS_SET,destcsv.<begin|line|end|discard>:<値>（serial_apply_setting から）。受けておくだけで、書くのは SAVE
static void serial_apply_destcsv(const char* key, const char* value) {
  const char* sub = key + 8;   // "destcsv." の後ろ
  if (!value) value = "";
  if (strcmp(sub, "begin") == 0) {
    s_destcsv.begin(DESTCSV_MAX_ENTRIES);
    Serial.printf("PONS:SETTINGS_OK,%s,%d,%d\r\n", key, DESTCSV_MAX_ENTRIES, DESTCSV_LINE_MAX);
  } else if (strcmp(sub, "discard") == 0) {
    s_destcsv.discard();
    Serial.printf("PONS:SETTINGS_OK,%s,\r\n", key);
  } else if (strcmp(sub, "line") == 0) {
    const char* names[NUM_BUILTIN_DESTINATIONS];   // 内蔵と同じ名前の行は断る
    for (int i = 0; i < NUM_BUILTIN_DESTINATIONS; i++) names[i] = extradestinations[i].name;
    const char* err = s_destcsv.add_line(value, names, NUM_BUILTIN_DESTINATIONS);   // 断ったら受けた分ごと捨てている
    if (err) { Serial.printf("PONS:SETTINGS_ERR,%s,%s\r\n", err, key); return; }
    // 受けた行をそのまま返す（Re:PONS が送った行と比べる）
    Serial.printf("PONS:SETTINGS_OK,%s,%d,%s\r\n", key, s_destcsv.lines, value);
  } else if (strcmp(sub, "end") == 0) {
    // 値: <行数>,<目的地の数>,<CRC32（16 進 8 桁）>。中身（各行 + '\n' を並べたもの）の CRC32 を Re:PONS と比べる
    uint32_t crc = 0;
    if (!s_destcsv.end(value, &crc)) { Serial.printf("PONS:SETTINGS_ERR,BAD_VALUE,%s\r\n", key); return; }
    Serial.printf("PONS:SETTINGS_OK,%s,%d,%d,%08lX\r\n", key, s_destcsv.lines, s_destcsv.entries, (unsigned long)crc);
  } else {
    Serial.printf("PONS:SETTINGS_ERR,UNKNOWN_KEY,%s\r\n", key);
    return;
  }
  Serial.flush();
}

// PONS:SETTINGS_SAVE の続き。end まで受けた中身があれば destinations.csv を書き直す。書かなかったときも true
static bool save_destcsv_file() {
  if (s_destcsv.stage != DestCsvStage::READY) return true;
  // 前の保存が入れ替えの途中で失敗して .tmp しか無ければ、先に戻す（下で .tmp を作り直すと前の中身が消える）
  if (!SD.exists(DESTCSV_FILE) && SD.exists(DESTCSV_TMP_FILE)) SD.rename(DESTCSV_TMP_FILE, DESTCSV_FILE);
  if (s_destcsv.blank()) {
    // 中身が空 → ファイルごと消す（内蔵の目的地だけで動く）
    SD.remove(DESTCSV_TMP_FILE);
    if (SD.exists(DESTCSV_FILE) && !SD.remove(DESTCSV_FILE)) {
      log_sd("ERR destinations save: cannot remove destinations.csv");
      return false;
    }
    log_sd("PC DESTINATIONS: destinations.csv removed (no lines) (next boot)");
    return true;
  }
  // ★ tmp に書き切ってから入れ替える（save_pilon_override_file() と同じ）。消してから名前を変えるまでの隙に切れたときは、
  //   load_destinations() が残った tmp を戻して読む
  FsFile file;
  if (!file.open(DESTCSV_TMP_FILE, O_WRONLY | O_CREAT | O_TRUNC)) {
    log_sd("ERR destinations save: cannot open .tmp");
    return false;
  }
  bool ok = file.write((const uint8_t*)s_destcsv.buf, (size_t)s_destcsv.len) == (size_t)s_destcsv.len;
  ok &= !file.getWriteError();
  ok &= file.close();
  if (!ok) {
    SD.remove(DESTCSV_TMP_FILE);
    log_sd("ERR destinations save: write failed (old file kept)");
    return false;
  }
  if (SD.exists(DESTCSV_FILE) && !SD.remove(DESTCSV_FILE)) {
    SD.remove(DESTCSV_TMP_FILE);
    log_sd("ERR destinations save: cannot remove old file");
    return false;
  }
  if (!SD.rename(DESTCSV_TMP_FILE, DESTCSV_FILE)) {
    log_sd("ERR destinations save: rename failed (.tmp is kept and read at next boot)");
    return false;
  }
  // 書いた目的地を残す（3 台の食い違いを後から突き止めるため）。log_sd() は 1 行ごとに sync するので、" | " でつないでまとめる
  log_sdf("PC DESTINATIONS saved: %d entries, %d lines (next boot)", s_destcsv.entries, s_destcsv.lines);
  char acc[224];
  int alen = 0;
  int p = 0;
  while (p < s_destcsv.len) {
    const char* nl = (const char*)memchr(s_destcsv.buf + p, '\n', (size_t)(s_destcsv.len - p));
    const int end = nl ? (int)(nl - s_destcsv.buf) : s_destcsv.len;
    const int n = end - p;
    if (n > 0 && s_destcsv.buf[p] != '#') {
      if (alen > 0 && alen + 3 + n >= (int)sizeof(acc)) { log_sdf("PC DEST %s", acc); alen = 0; }
      alen += snprintf(acc + alen, sizeof(acc) - (size_t)alen, "%s%.*s", alen ? " | " : "", n, s_destcsv.buf + p);
    }
    p = end + 1;
  }
  if (alen > 0) log_sdf("PC DEST %s", acc);
  return true;
}

void load_destinations(){
  // Re:PONS からの保存が入れ替えの途中（古いのを消して名前を変える前）で切れていたら、書き切った tmp を戻す
  if (!SD.exists(DESTCSV_FILE) && SD.exists(DESTCSV_TMP_FILE)) {
    const bool r = SD.rename(DESTCSV_TMP_FILE, DESTCSV_FILE);
    log_sdf("destinations.csv missing, restored from .tmp: %s", r ? "ok" : "FAILED");
  }
  FsFile myFile = SD.open(DESTCSV_FILE);
  if (!myFile) {
    return;
  }
  int added = 0, rejected = 0, same = 0;
  while (myFile.available() && destinations_count < MAX_DESTINATIONS) {
    String line = myFile.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;
    if (line[0] == '#') continue;               // コメント行（上書きファイルと流儀を揃える）
    const int r = process_destinationcsv_line(line);
    if      (r == DESTCSV_ADDED)     added++;
    else if (r == DESTCSV_SAME_NAME) same++;
    else                             rejected++;
  }
  myFile.close();
  // 捨てた行は必ず残す。黙って無視すると「書いたはずの目的地が出ない」原因に辿り着けない。
  log_sdf("DESTINATIONS: %d added, %d ignored, %d same name skipped", added, rejected, same);
}

// SD カードを初期化し、地図・目的地・設定を読み込む。
// trycount: 1回の呼び出しで SDIO を試みる最大回数。失敗時は SD_BEGIN_RETRY_MS 待って再試行する。
// 成功時: FAT タイムスタンプコールバック登録 → ログ記録 → init_mapdata / load_destinations / loadSettings を実行。
// 失敗時: sdInitialized=false のまま処理を戻す（Core1 タスクはエラーをユーザーに報告する）。
// SDIO / SPI フォールバック状態
// setup_sd() 自体が SDIO 失敗を 5 回繰り返した場合に SPI に切り替える（呼び出し回数カウント方式）。
// SDIO が復活した場合は自動的に SDIO に戻る。
static bool sd_use_spi = false;
static int sdio_fail_count = 0;  // setup_sd() が SDIO 失敗した累計呼び出し回数
static int sd_setup_count = 0;   // setup_sd() の累計呼び出し回数
// 目的地・パイロン座標を SD から構築済みか。SD 復旧時の二重追加と
// currentdestination のリセットを防ぐ（init_mapdata() の mapdatainitialized と同じ役割）。
static bool destinations_loaded = false;
// settings.txt を一度でも読める状態で試したか。下の setup_sd() を参照。
// ★ Core1 が立て、Core0（link_setup）が読む。**volatile 必須。**
//   Core0 は startup_demo_tft() で sd_setup_complete を待つので、通常はここが
//   true になってから link_setup() が走る。ただしあの待ちには 5 秒の上限があり、
//   超えると Core0 は先へ進む。そのときだけ「設定が入る前に無線を設定した」状態に
//   なるので、link_setup() がこの値をログに残して後から分かるようにしてある。
volatile bool settings_loaded = false;

bool get_sd_use_spi()    { return sd_use_spi; }
int  get_sd_setup_count(){ return sd_setup_count; }

static void reset_open_files_before_reinit();

void setup_sd(int trycount, bool load_settings){
  ASSERT_SD_CORE1("setup_sd");
  sd_setup_count++;
  sdInitialized = false;
  // 前回の成功から SD.begin(SDIO) が失敗した回数と、失敗ごとの時刻・エラーコード・所要時間。
  // 失敗中は log.txt に書けないので、次に成功したときの SD INIT 行にまとめて出して消す。
  // 呼び出しをまたいで持ち越すのは、起動時に全部外れて try_sd_recovery() で復帰した場合も
  // 起動時の失敗の中身を残すため。入りきらない分は捨てる（先頭の失敗ほど大事）。
  static int  sdio_try_failed = 0;
  static char sdio_fail_desc[160] = "";
  if (sd_setup_count > 1) {
    reset_open_files_before_reinit();
  }

  // --- SDIO 試行（SPI モード中はスキップ）---
  if (!sd_use_spi) {
    for (int i = 0; i < trycount; i++) {  // trycount 回だけ試行
      const uint32_t t0 = millis();
      sdInitialized = SD.begin(SdioConfig(RP_CLK_GPIO, RP_CMD_GPIO, RP_DAT0_GPIO));
      if (sdInitialized) break;
      // 失敗の中身を覚えておき、成功したときの SD INIT 行に並べる（失敗中は log.txt に書けないため）。
      // err=0 ならカードの初期化は通っていて、FAT ボリュームのマウントで落ちている。
      // err=0x01（CMD0）で 300ms かかっていたら、カードではなく PIO が動いていない
      // （CMD0 は応答を待たない。上の SdFat の版の説明を参照）。
      int n = (int)strlen(sdio_fail_desc);
      if (n < (int)sizeof(sdio_fail_desc) - 1) {
        snprintf(sdio_fail_desc + n, sizeof(sdio_fail_desc) - n, " [@%lums err=0x%02X data=0x%lX %lums]",
                 (unsigned long)t0, (unsigned)SD.sdErrorCode(), (unsigned long)SD.sdErrorData(),
                 (unsigned long)(millis() - t0));
      }
      sdio_try_failed++;
      if (i + 1 < trycount) delay(SD_BEGIN_RETRY_MS);  // 最後の失敗のあとは待たない
    }
  }

  if (sdInitialized) {
    sdio_fail_count = 0;  // SDIO 成功 → カウンターリセット
    sd_use_spi = false;
  } else {
    sdio_fail_count++;    // SDIO 失敗 → 呼び出し回数をカウント
    DEBUG_PLN(20260309, "SDIO failed.");

    // --- setup_sd が 5 回連続 SDIO 失敗したら SPI にフォールバック ---
    if (sdio_fail_count >= 5) {
      DEBUG_PLN(20260309, "5 SDIO failures. Trying SPI fallback...");
      SPI.setRX(RP_DAT0_GPIO);   // GPIO4 = DAT0 → MISO
      SPI.setTX(RP_CMD_GPIO);    // GPIO3 = CMD  → MOSI
      SPI.setSCK(RP_CLK_GPIO);   // GPIO2 = CLK  → SCK
      SPI.begin();
      sdInitialized = SD.begin(SdSpiConfig(SD_CS_SPI_PIN, DEDICATED_SPI, SD_SCK_MHZ(16)));
      if (sdInitialized) {
        sd_use_spi = true;
        sdio_fail_count = 0;  // SPI 成功 → カウンターリセット
        DEBUG_PLN(20260309, "SD SPI fallback OK.");
      }
    }
  }

  if (!sdInitialized) {
    DEBUG_PLN(20260208, "SD init failed.");
    sd_setup_complete = true;  // 失敗でも完了を通知（Core0 が無限待機しないように）
    return;
  }

  sdError = false;
  SdFile::dateTimeCallback(dateTime);
  // 行頭の "SD INIT" は tools/createmovie_csv2mp4.py が前方一致で読むので変えないこと。
  // fails は前回の成功から SDIO が失敗した回数。[@起動からの ms err=SdFat のエラーコード data=… 所要 ms]。
  log_sdf(sd_use_spi ? "SD INIT SPI (fails=%d%s)" : "SD INIT (fails=%d%s)", sdio_try_failed, sdio_fail_desc);
  sdio_try_failed   = 0;
  sdio_fail_desc[0] = '\0';

  // 過放電ラッチの裏コマンド解除（SD ルートに BATT_UNLOCK_FILENAME があるだけで発動・中身照合なし）。
  // ★ 先に SD.remove() の成功を確認してからラッチを解除する（フェイルセーフ順序）:
  //   削除に失敗したままフラッシュのラッチだけ消すと、batt_unlock.txt がカード上に残り続けて
  //   次回の過放電発生時も起動と同時に自動解除されてしまうため。
  //   SdFat では開いているファイルは remove できないので、通常ファイルであることを確認して閉じてから消す。
  if (SD.exists(BATT_UNLOCK_FILENAME)) {
    bool is_file = false;
    FsFile uf = SD.open(BATT_UNLOCK_FILENAME, FILE_READ);
    if (uf) {
      is_file = !uf.isDir();
      uf.close();
    }
    if (is_file) {
      const bool removed = SD.remove(BATT_UNLOCK_FILENAME);
      if (!removed) {
        log_sd("ERR BATT LATCH UNLOCK aborted: failed to remove " BATT_UNLOCK_FILENAME);
      } else {
        uint16_t ev = 0, rst = 0, mv = 0;
        const bool cleared = power_latch_unlock_core1(&ev, &rst, &mv);
        stop_overdischarge_alert_core1();
        if (cleared) {
          log_sdf("BATT OVERDISCHARGE LATCH CLEARED via SD (events=%u resets=%u last=%.2fV removed=1)",
                  (unsigned)ev, (unsigned)rst, mv / 1000.0f);
        } else {
          log_sd("BATT LATCH UNLOCK file removed on SD (already clear)");
        }
      }
    }
  }
  batt_min_load_sd();   // 過放電のあとの一番低い電圧（解除の判断の材料。SD を開き直すたびに読み直す）

  init_mapdata();

  // ★ 目的地とパイロン座標の構築は「最初に SD を掴めた 1 回だけ」。
  //   setup_sd() は try_sd_recovery() から**飛行中にも**呼ばれる。init_mapdata() には
  //   二重ロード防止があるのに、こちらに無かったため次の 3 つが起きていた。
  //     1. 上書きファイルが無い場合 … load_destinations() が SD の目的地を末尾へ
  //        **もう一度追加**する。復旧のたびに増え続け、最後は MAX_DESTINATIONS で溢れる。
  //     2. 上書きファイルがある場合 … init_destinations() が currentdestination を 0 に
  //        戻す。復旧時は load_settings=false なので setDestination() で復元されず、
  //        **パイロットが選んだ目的地が黙って PLATHOME に変わる**。
  //     3. init_destinations() を飛行中に走らせると、Core0 が描画ループから読んでいる
  //        extradestinations[] を Core1 が作り直すことになる。
  //        （この 3 番目は navdata.cpp 側でも対策済み。解放をやめて差し替えだけにしたので、
  //          最悪でも 1 フレーム古い座標を読むだけで、解放済み領域は踏まない。）
  //   起動時に SD を掴めなかった場合は destinations_loaded が false のままなので、
  //   後から復旧したときに 1 回だけ正しく読み込まれる。
  if (!destinations_loaded) {
    // パイロン座標の上書きを先に適用してから目的地を作り直す。
    // init_destinations() は setup1() で既定値のまま一度呼ばれているので、
    // 上書きがあったときだけ新しい座標で登録し直す（内部で前回分を解放する）。
    load_pilon_override();
    if (pilon_override_loaded) init_destinations();
    load_destinations();
    destinations_loaded = true;
  }
  // ★ **まだ一度も読めていないなら、load_settings=false でも必ず読む。**
  //   setup_sd() は起動時（load_settings=true）と try_sd_recovery()（false）から呼ばれる。
  //   false にしてあるのは「ユーザーが操作中の設定値を復旧で上書きしない」ためだが、
  //   その理屈が成り立つのは **すでに読み終わっている場合だけ**。
  //   起動時に SD を 1 回で掴めなかった（SDIO のリトライは 1 回）ときは、以前は
  //   ここを素通りしていたので **settings.txt が一度も読まれないまま飛んでいた**。
  //   volume / destination / navigation_mode に加えて link_mode と link_group まで
  //   既定値（OFF / 0）に戻るため、機体が送信しないまま離陸することになる
  //   （起動音声が鳴らない＝無線 OFF なので気づけはするが、気づけるだけ）。
  //
  //   ファイルが無い場合も「読める状態で試した」ので完了扱いにする。既定値で正しく、
  //   復旧のたびに開き直す意味が無いため。
  // 意図して直さない（2026-11-14 の監査）: SD の復旧で読むときは Core0 が動いているが、書く値はどれも範囲内の正しい値（scale の途中読みも化けない）。遅れて効くのは意図どおり。ただし Auto10km のフェーズは位置で決まっていれば上書きしない（finish_auto10k_load()）
  if (load_settings || !settings_loaded) {
    const bool ok = loadSettings();
    if (!ok) {
      DEBUGW_PLN(20250508, "Error loading settings.");
    }
    settings_loaded = true;
    // ★ 読み込めた値を log.txt に残す。
    //   settings.txt は機体ごとに違う唯一の設定で、無線の 3 台一致
    //   （link / ch / sf / grp）はここが正しくないと成立しない。
    //   「設定したつもりで入っていなかった」を後から突き止められるようにする。
    //   読めなかったときは既定値で走っているので、その旨も一緒に残す。
    log_sdf("SETTINGS LOADED%s link=%u ch=%u sf=%u grp=%c",
            ok ? "" : " (FAILED, defaults)",
            link_mode_setting, link_radio_ch, link_radio_profile, link_group_letter(link_group));
    // ★ 下限と上限が逆（または同じ）なら両方を既定へ戻す。行は別々に読まれるので 1 本ずつは確かめられない。
    //   逆のままだと推定 IAS* がいつも上限に張り付いた灰色の箱になる（2026-11-10 まで素通りしていた）。
    if (!(attitude_get_airspeed_min() < attitude_get_airspeed_max())) {
      log_sdf("ERR airspeed_min %.2f >= airspeed_max %.2f -> defaults %.2f..%.2f",
              attitude_get_airspeed_min(), attitude_get_airspeed_max(),
              (double)AIRSPEED_MIN_MPS, (double)AIRSPEED_MAX_MPS);
      attitude_set_airspeed_min(AIRSPEED_MIN_MPS);
      attitude_set_airspeed_max(AIRSPEED_MAX_MPS);
    }
    // 対気速度モデルの設定値。風の推定にも使う。
    // 「SD に書いたつもりで効いていなかった」を後から突き止められるようにする。
    log_sdf("AIRSPEED MODEL v0=%.2f k=%.2f range %.2f..%.2f weight=%.2fkg",
            attitude_get_airspeed_v0(),  attitude_get_airspeed_k(),
            attitude_get_airspeed_min(), attitude_get_airspeed_max(), attitude_get_airspeed_weight_kg());
  }
  sd_setup_complete = true;  // 全 SD 初期化処理完了を Core0 に通知
}

// ============================================================
// リプレイ再生（PONS の飛行 CSV を直接再生する）
//
// 旧実装は Python で NMEA に変換した replay.csv 専用だったが、v6 では
// SD に保存されている飛行 CSV（YYYY-MM-DD_HHMM.csv, 2Hz）をそのまま再生する。
// CSV のヘッダを「列名」で解釈するため、v5（6列）～v6（10列）まで無加工で扱える。
//
// 役割分担:
//   Core1 (このファイル) … ファイルを開きっぱなしにして行を読み、パースしてリングに積むだけ
//   Core0 (gnss.cpp)      … リングから「再生時刻に達した行」を取り出して stored_* に反映する
// 単一 producer / 単一 consumer のリングなので積むほうに mutex は不要。
// （スロットへ書き込んでから head を進める順序を必ず守ること）
// ★ 例外は init_replay() の巻き戻し（消費側の tail も書く）。そこと replay_pop() だけ taskQueueMutex で守る。
// ============================================================

// ===== リプレイ再生用変数 =====
volatile ReplayRow replay_rows[REPLAY_BUF_SIZE];  // 先読みした CSV 行のリングバッファ
volatile uint8_t replay_head = 0;                 // Core1 が書き込む位置
volatile uint8_t replay_tail = 0;                 // Core0 が読み出す位置
volatile bool replay_eof = false;                 // ファイル末尾に到達した
// ★ 選ばれたファイルが**そもそも再生できない**（開けない・ヘッダが無い）。
//   これを持たないと、Core0 が「末尾に達した」と同じ扱いでループ再生しようとして
//   init を延々と繰り返す。地図は固まったまま SD を叩き続ける。
//   Core1 が立て、Core0 が見てリプレイを解除する（set_replaymode は Core0 の処理を伴う）。
volatile uint8_t replay_file_bad = REPLAY_BAD_NONE;
// 再生時計のリセット通知。init_replay()（Core1）が加算し、Core0 が値の変化を見て
// 自分の持つ仮想時刻を 0 に戻す。32bit の単純な増加なので排他は不要。
volatile uint32_t replay_init_seq = 0;
char replay_filename[REPLAY_FILENAME_LEN] = "";   // 再生対象ファイル（"" = 未選択）
static bool replay_flight_only = true;            // PLAY FLIGHT ONLY（静止区間をスキップ）。既定 YES
static int  replay_speed = 1;                     // 再生速度の倍率（1 / 2 / REPLAY_SPEED_FAST）

// 飛行 CSV のファイルハンドル。SD.open()/close() を毎回呼ぶのではなく静的 FsFile を
// 使い回すことで open/close 時の SDIO ハングリスクを最小化する（実処理は saveCSV()）。
// init_replay() からも flush するため、ここで定義している。
static FsFile csvFileStatic;  // セッション中開きっぱなし。SDエラー時のみ close。

static FsFile replayFileStatic;      // セッション中は開きっぱなし（SDIOハングリスク低減のため）
static int8_t replay_col[REPLAY_COL_COUNT];  // 列名 → CSV上の列インデックス（-1 = その列は無い）
static uint32_t replay_header_pos = 0;      // 現在の列マップを定義したヘッダのファイル位置
static uint32_t replay_csv_t0_ms = 0;        // CSV 先頭データ行の時刻（0時からのms）
static uint32_t replay_prev_ms = 0;          // 直前行の時刻（日跨ぎ検出用）
static uint32_t replay_day_offset_ms = 0;    // 日跨ぎ補正の累積 [ms]
static bool replay_t0_valid = false;         // 先頭行の時刻を確定済みか

// --- PLAY FLIGHT ONLY 用のタイムライン圧縮 ---
// 静止行を捨てるだけでは、残った行が元の時刻を保持しているため再生が静止区間で
// 待ち続けてしまう。スキップした区間の長さを累積し、以降の行の再生時刻から
// 差し引くことで、静止区間を詰めて再生する。
static uint32_t replay_skipped_ms = 0;         // スキップした区間の累計 [ms]
static uint32_t replay_leadin_until_abs = 0;   // この絶対時刻までは静止していても再生する（助走区間）

// 巻き戻し候補には、その行を読むためのヘッダも保持する。
struct ReplayLeadinRow {
  uint32_t pos;
  uint32_t abs_ms;
  uint32_t header_pos;
};
static ReplayLeadinRow replay_leadin[REPLAY_LEADIN_SLOTS];

// CSV ヘッダで探す列名。並びは ReplayCol の enum と一致させること。
// ★ 姿勢・風の列名は **data/（自機飛行 CSV）と received/（受信ログ）の両方**で共通。
static const char* const replay_col_names[REPLAY_COL_COUNT] = {
  "latitude", "longitude", "gs", "truetrack", "gnss_altitude",
  "kf_altitude", "kf_vspeed", "pressure", "date", "time",
  "numsat", "voltage",
  "roll", "pitch", "yaw",
  "pitch_avg", "roll_trim", "yaw_acc95", "wind_mps", "wind_dir",
  "tas_mps", "hdr", "alpha_avg"
};

// 旧バージョンの CSV 用の別名。同じ並びで、無い列は nullptr。
// v0.923 以前は GNSS 高度の列名が "Altitude" だったため、それも受け付ける。
static const char* const replay_col_alias[REPLAY_COL_COUNT] = {
  nullptr, nullptr, nullptr, nullptr, "altitude",
  nullptr, nullptr, nullptr, nullptr, nullptr,
  nullptr, nullptr,
  nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
  nullptr, nullptr
};

// ===== 再生元フォルダ =====
// false = SD ルートの飛行 CSV（自機のログ）
// true  = received/ の受信ログ（無線で受け取った機体のログ）
// ★ 一覧には常にどちらか一方だけを出す。混ぜないので、ページ計算もファイル
//   インデックスも「1 フォルダぶん」のままでよい（既存の計算に手を入れない）。
static bool replay_from_received = false;

void toggle_replay_from_received(){ replay_from_received = !replay_from_received; }
const char* replay_source_dir()   { return replay_from_received ? REPLAY_RECEIVED_DIR : REPLAY_FLIGHT_DIR; }
const char* replay_source_prefix(){ return replay_from_received ? REPLAY_RECEIVED_DIR "/" : REPLAY_FLIGHT_DIR "/"; }

// 再生中ファイルのフォルダを除いた部分。設定画面の "REPLAY: xxx >" 用。
const char* replay_filename_base() {
  const char* slash = strrchr(replay_filename, '/');
  return slash ? slash + 1 : replay_filename;
}

// 一覧の name（ファイル名のみ）が、いま再生中のファイルか。
// ★ **フルパスで比べること。** ルートと received/ には同じ日時のファイルが
//   同じ名前で並ぶ（どちらも YYYY-MM-DD_HHMM.csv）ので、ファイル名だけで
//   比べると別フォルダの同名ファイルを「再生中」と誤って緑にしてしまう。
bool replay_filename_is(const char* name) {
  char path[REPLAY_FILENAME_LEN];
  snprintf(path, sizeof(path), "%s%s", replay_source_prefix(), name);
  return strcmp(replay_filename, path) == 0;
}

// 大文字小文字を無視した文字列比較（strcasecmp 相当）。前後の空白も無視する。
static bool replay_name_match(const char* token, const char* name) {
  while (*token == ' ' || *token == '\t') token++;
  while (*token && *name) {
    char a = *token, b = *name;
    if (a >= 'A' && a <= 'Z') a += 32;
    if (b >= 'A' && b <= 'Z') b += 32;
    if (a != b) return false;
    token++; name++;
  }
  // token 側の末尾に空白・CR・LF が残っていても一致とみなす
  // （ヘッダ行の最終列は fgets が付けた改行を含むため、これを無視しないと
  //   "time" が最終列にある CSV で列を見つけられなくなる）
  while (*token == ' ' || *token == '\t' || *token == '\r' || *token == '\n') token++;
  return (*token == '\0' && *name == '\0');
}

// CSV 1行から n 番目（0始まり）のフィールドを取り出して out にコピーする。
// 戻り値: 取り出せたら true。フィールドが存在しない場合は false。
static bool replay_get_field(const char* line, int index, char* out, size_t outsize) {
  if (index < 0) return false;
  int field = 0;
  const char* p = line;
  while (field < index) {
    p = strchr(p, ',');
    if (p == nullptr) return false;
    p++;
    field++;
  }
  const char* end = strchr(p, ',');
  size_t len = (end == nullptr) ? strlen(p) : (size_t)(end - p);
  if (len >= outsize) len = outsize - 1;
  memcpy(out, p, len);
  out[len] = '\0';
  // 末尾の CR / 空白を除去
  while (len > 0 && (out[len-1] == '\r' || out[len-1] == '\n' || out[len-1] == ' ')) {
    out[--len] = '\0';
  }
  return (len > 0);
}

// 指定した列の値を float として取り出す。列が無い / 空なら false を返し val は変更しない。
static bool replay_get_float(const char* line, ReplayCol col, float* val) {
  char buf[24];
  if (!replay_get_field(line, replay_col[col], buf, sizeof(buf))) return false;
  *val = atof(buf);
  return true;
}

// "HH:MM:SS" または "HH:MM:SS.cc" を 0時からのミリ秒に変換する。
// 戻り値: 変換できたら true。cs には centisecond（0-99）を返す。
static bool replay_parse_time(const char* s, uint32_t* ms, int* h, int* m, int* sec, int* cs) {
  int hh = 0, mm = 0, ss = 0, cc = 0;
  int n = sscanf(s, "%d:%d:%d.%d", &hh, &mm, &ss, &cc);
  if (n < 3) return false;                   // v5 は ".cc" が無いので n==3 で正常
  if (n < 4) cc = 0;
  if (hh < 0 || hh > 23 || mm < 0 || mm > 59 || ss < 0 || ss > 60) return false;
  *ms  = ((uint32_t)hh * 3600UL + (uint32_t)mm * 60UL + (uint32_t)ss) * 1000UL + (uint32_t)cc * 10UL;
  *h = hh; *m = mm; *sec = ss; *cs = cc;
  return true;
}

// "YYYY-MM-DD" を分解する。
// 意図して直さない（2026-11-14 の監査）: CSV の日付・時刻・NaN の範囲の検査は最小限（壊れた CSV への耐性は見送り）
static bool replay_parse_date(const char* s, int* y, int* mo, int* d) {
  return (sscanf(s, "%d-%d-%d", y, mo, d) == 3);
}

// リングバッファの空きスロット数を返す（Core1 側から使用）。
static uint8_t replay_free_slots() {
  uint8_t used = (uint8_t)((replay_head - replay_tail) & (REPLAY_BUF_SIZE - 1));
  return (REPLAY_BUF_SIZE - 1) - used;  // 1 スロットは満杯/空の区別用に常に空けておく
}

// Core0 から呼ぶ: 未消費の行があるか。
bool replay_available() {
  return replay_head != replay_tail;
}

// Core0 から呼ぶ: 次に再生すべき行の再生時刻 [ms]。行が無い場合の戻り値は不定。
uint32_t replay_peek_t_ms() {
  return replay_rows[replay_tail].t_ms;
}

// Core0 から呼ぶ: 先頭の行を取り出す。取り出せたら true。
// ★ **taskQueueMutex の中で取り出す。** ふだんは単一 producer / 単一 consumer で排他は要らないが、
//   init_replay()（Core1）だけは消費側の replay_tail も 0 に戻す。ここが tail を読んでから書くまでの間に
//   それが割り込むと、古い tail + 1 が残って head = 0 との差が「未消費の行」に見え、
//   前のファイルの行を 10 行以上まとめて取り出す（大きい t_ms の行で再生が止まって見える）。
//   ファイルを切り替えた瞬間だけの狭い窓だが、守るのは数十バイトのコピーだけなので軽い。
bool replay_pop(ReplayRow* out) {
  mutex_enter_blocking(&taskQueueMutex);
  if (replay_head == replay_tail) { mutex_exit(&taskQueueMutex); return false; }
  // volatile 配列からのコピー（構造体代入は volatile 不可なのでメンバ単位でコピーする）
  volatile ReplayRow* src = &replay_rows[replay_tail];
  out->lat = src->lat;               out->lon = src->lon;
  out->gs = src->gs;                 out->ttrack = src->ttrack;
  out->gnss_altitude = src->gnss_altitude;     out->kf_altitude = src->kf_altitude;
  out->kf_vspeed = src->kf_vspeed;   out->pressure = src->pressure;
  out->voltage = src->voltage;       out->numsat = src->numsat;
  out->have = src->have;             out->t_ms = src->t_ms;
  out->year = src->year;             out->month = src->month;   out->day = src->day;
  out->hour = src->hour;             out->minute = src->minute; out->second = src->second;
  out->centisecond = src->centisecond;
  // 姿勢ログ由来の値。ここに書き忘れると have だけ立って値がスタックのゴミになる
  // （2026 大会リプレイでロールが +168 になった不具合の原因）。
  // ReplayRow にメンバを足したら必ずこの関数にも足すこと。
  out->roll = src->roll;             out->pitch = src->pitch;
  out->yaw = src->yaw;               out->pitch_avg = src->pitch_avg;
  out->alpha_avg = src->alpha_avg;
  out->roll_trim = src->roll_trim;   out->yaw_acc95 = src->yaw_acc95;
  out->wind_mps = src->wind_mps;     out->wind_dir = src->wind_dir;
  out->ias = src->ias;               out->hdr = src->hdr;
  replay_tail = (replay_tail + 1) & (REPLAY_BUF_SIZE - 1);
  mutex_exit(&taskQueueMutex);
  return true;
}

// Core0 から呼ぶ: バッファに空きがあるか（補充依頼を出すかの判断用）。
bool replay_buffer_has_space() {
  uint8_t used = (uint8_t)((replay_head - replay_tail) & (REPLAY_BUF_SIZE - 1));
  return used < (REPLAY_BUF_SIZE - 1);
}

// 選択中のファイル名を返す（設定画面のラベル表示用）。
const char* get_replay_filename() {
  return replay_filename;
}

// 再生対象ファイルを設定する。実際の読み込み開始は init_replay() で行う。
void set_replay_filename(const char* name) {
  strlcpy(replay_filename, name, sizeof(replay_filename));
}

// PLAY FLIGHT ONLY（静止区間をスキップして再生するか）の取得／設定。
bool get_replay_flight_only() { return replay_flight_only; }
void set_replay_flight_only(bool on) { replay_flight_only = on; }

// 再生速度の倍率。x1 → x2 → x(REPLAY_SPEED_FAST) の順に切り替える。
int  get_replay_speed() { return replay_speed; }
void cycle_replay_speed() {
  if      (replay_speed == 1) replay_speed = 2;
  else if (replay_speed == 2) replay_speed = REPLAY_SPEED_FAST;
  else                        replay_speed = 1;
}

// CSV のヘッダ行を列名で解釈し、replay_col[] に「その列が何列目か」を入れる（無い列は -1）。
// 列名は大文字小文字を無視して照合し、未知の列や空の列名（2026大会データに存在）は無視する。
static void replay_parse_header(const char* header, uint32_t pos) {
  replay_header_pos = pos;
  for (int i = 0; i < REPLAY_COL_COUNT; i++) replay_col[i] = -1;

  int index = 0;
  const char* p = header;
  while (p != nullptr && *p != '\0') {
    const char* end = strchr(p, ',');
    char token[24];
    size_t len = (end == nullptr) ? strlen(p) : (size_t)(end - p);
    if (len >= sizeof(token)) len = sizeof(token) - 1;
    memcpy(token, p, len);
    token[len] = '\0';

    for (int c = 0; c < REPLAY_COL_COUNT; c++) {
      if (replay_col[c] == -1 &&
          (replay_name_match(token, replay_col_names[c]) ||
           (replay_col_alias[c] != nullptr && replay_name_match(token, replay_col_alias[c])))) {
        replay_col[c] = (int8_t)index;
        break;
      }
    }
    index++;
    p = (end == nullptr) ? nullptr : end + 1;
  }
}

// リプレイ再生をファイル先頭から開始（またはループ再生のため再開）する。
// ファイルを開き直し、ヘッダから列マップを構築し、リングバッファを空にする。
void init_replay(){
  ASSERT_SD_CORE1("init_replay");
  if (replayFileStatic.isOpen()) replayFileStatic.close();

  // ★ 消費側（Core0）の tail も戻すので、replay_pop() と同じ taskQueueMutex の中で（理由は replay_pop）
  mutex_enter_blocking(&taskQueueMutex);
  replay_head = 0;
  replay_tail = 0;
  mutex_exit(&taskQueueMutex);
  replay_eof = false;
  replay_file_bad = REPLAY_BAD_NONE;
  replay_t0_valid = false;
  replay_csv_t0_ms = 0;
  replay_prev_ms = 0;
  replay_day_offset_ms = 0;
  replay_skipped_ms = 0;
  replay_leadin_until_abs = 0;
  replay_init_seq++;   // Core0 側の再生時計を 0 に戻させる

  // 飛行 CSV は 1.5 秒に 1 回しか flush していないため、リプレイに入って saveCSV() が
  // 呼ばれなくなると、直前の実飛行データが SdFat のバッファに残ったままになる。
  // リプレイ中に電源が切られると失われるので、ここで確実に書き出しておく。
  // （ファイルは閉じない。リプレイ終了後は同じファイルに追記を続ける）
  if (csvFileStatic.isOpen()) csvFileStatic.flush();

  if (replay_filename[0] == '\0') {
    DEBUGW_PLN(20260731, "REPLAY: no file selected");
    replay_eof = true; replay_file_bad = REPLAY_BAD_FILE;
    return;
  }
  if (!good_sd()) {
    // ★ ここで必ず「もう続けられない」と伝えること。
    //   以前は replay_eof だけを立てて戻っていた。Core0 は EOF を
    //   「末尾に着いた＝先頭からループ再生する」と解釈して INIT_REPLAY を投げ直すので、
    //   SD が復帰しない限り  init_replay() → !good_sd() → eof → init_replay() …
    //   と回り続け、地図が固まったままタスクキューを埋め続けていた。
    //   （replay_file_bad はまさにこの空回りを止めるために入れたフラグ）
    DEBUGW_PLN(20260731, "REPLAY: SD not available");
    replay_eof = true; replay_file_bad = REPLAY_BAD_NOSD;
    return;
  }

  replayFileStatic = SD.open(replay_filename, FILE_READ);
  if (!replayFileStatic) {
    DEBUGW_P(20260731, "REPLAY: cannot open ");
    DEBUGW_PLN(20260731, replay_filename);
    log_sdf("ERR REPLAY open failed: %s", replay_filename);
    replay_eof = true; replay_file_bad = REPLAY_BAD_FILE;
    return;
  }

  // 1行目 = ヘッダ。列名から列マップを作る。
  // ★ **received/ のヘッダは 230 文字、data/ は 190 文字ある**（2026-11-07 に tas_mps,hdr、2026-11-20 に received/ へ sacc_mps を足したあと）。ここを切り詰めると、切れた列は
  //   「名前が壊れたトークン」または「存在しない列」になり、静かに -1 のまま残る。
  //   列を足すときはここも必ず見直すこと。
  char header[320];
  int n = replayFileStatic.fgets(header, sizeof(header));
  if (n <= 0) {
    log_sdf("ERR REPLAY empty file: %s", replay_filename);
    replayFileStatic.close();          // 他の失敗経路と揃える（開きっぱなしにしない）
    replay_eof = true; replay_file_bad = REPLAY_BAD_FILE;
    return;
  }
  replay_parse_header(header, 0);

  // 最低限 latitude / longitude / time が無ければ再生できない
  if (replay_col[RCOL_LAT] < 0 || replay_col[RCOL_LON] < 0 || replay_col[RCOL_TIME] < 0) {
    DEBUGW_PLN(20260731, "REPLAY: header missing lat/lon/time");
    log_sdf("ERR REPLAY bad header: %s", replay_filename);
    replayFileStatic.close();
    replay_eof = true; replay_file_bad = REPLAY_BAD_FILE;
    return;
  }
  log_sdf("REPLAY start: %s", replay_filename);
}


// 静止区間の先頭行に来たときに呼ぶ（PLAY FLIGHT ONLY 有効時のみ）。
// 区間がどこで終わる（＝機体が動き出す）かを先読みし、
//   ・静止が REPLAY_LEADIN_MS 未満  → 一切スキップせずそのまま再生する
//   ・静止が REPLAY_LEADIN_MS 以上  → 動き出しの REPLAY_LEADIN_MS 手前まで飛ばす
// いずれの場合もファイル位置を再生を再開すべき行まで seek で巻き戻して戻る。
// 動き出しの手前を「助走」として残すのは、いきなり動き出すと表示や警告音が
// 実際の飛行開始と食い違って見えるため。
//
// run_start_pos / run_start_abs: 静止区間の先頭行のファイル位置と絶対時刻
// 戻り値: false なら静止のままファイル末尾に到達した
static bool replay_handle_stationary_run(uint32_t run_start_pos, uint32_t run_start_abs) {
  // 走査中に進んでしまう日跨ぎ判定用の状態を保存しておき、seek で戻すときに復元する
  uint32_t saved_prev_ms   = replay_prev_ms;
  uint32_t saved_day_offset = replay_day_offset_ms;

  // 区間の先頭を最初の候補として登録する
  const ReplayLeadinRow start = {run_start_pos, run_start_abs, replay_header_pos};
  replay_leadin[0] = start;
  uint8_t head = 1, count = 1;

  char line[320], buf[24];
  uint32_t move_abs = 0;
  uint32_t last_abs = run_start_abs;
  bool found_move = false;
  int scanned = 0;

  while (scanned < REPLAY_SCAN_MAX) {
    // 長い地上待機を読み飛ばす間も音を途切れさせない（最大 REPLAY_SCAN_MAX 行。再生を始めた直後の退場音と重なる。2026-11-14）
    if ((scanned & 63) == 63) loop_sound();
    uint32_t pos = (uint32_t)replayFileStatic.position();
    int n = replayFileStatic.fgets(line, sizeof(line));
    if (n <= 0) {
      // 静止したままファイル末尾。残りは再生する意味がないので終了扱いにする。
      return false;
    }
    scanned++;
    if (strncmp(line, "latitude,", 9) == 0) {
      replay_parse_header(line, pos);
      continue;
    }

    uint32_t tod; int hh, mm, ss, cc;
    if (!replay_get_field(line, replay_col[RCOL_TIME], buf, sizeof(buf))) continue;
    if (!replay_parse_time(buf, &tod, &hh, &mm, &ss, &cc)) continue;
    // 日跨ぎ補正（本体のループと同じ処理）
    if (tod + 60000UL < replay_prev_ms) replay_day_offset_ms += 86400000UL;
    replay_prev_ms = tod;
    uint32_t abs_ms = tod + replay_day_offset_ms;
    last_abs = abs_ms;

    float gs_val;
    if (replay_get_float(line, RCOL_GS, &gs_val) && gs_val > REPLAY_MIN_GS) {
      move_abs = abs_ms;      // ここで動き出した
      found_move = true;
      break;
    }

    // まだ静止 → 直近 REPLAY_LEADIN_SLOTS 行のファイル位置を保持する
    replay_leadin[head] = {pos, abs_ms, replay_header_pos};
    head = (head + 1) % REPLAY_LEADIN_SLOTS;
    if (count < REPLAY_LEADIN_SLOTS) count++;
  }

  if (!found_move) {
    // 走査上限に達した（非常に長い静止区間）。ここまでを飛ばしたことにして
    // 現在位置からそのまま続行する（seek で戻さないので日跨ぎ判定の状態も進めたままにする）。
    // 次の行もまた静止なら改めて先読みが走るので、Core1 を長時間占有せずに少しずつ処理が進む。
    replay_skipped_ms += last_abs - run_start_abs;
    return true;
  }

  // ここから先は seek でファイル位置を巻き戻すので、走査中に進めた
  // 日跨ぎ判定用の状態も区間先頭の時点まで戻す（戻した行を読み直すため）
  replay_prev_ms       = saved_prev_ms;
  replay_day_offset_ms = saved_day_offset;

  // 再生を再開する位置を決める
  ReplayLeadinRow resume = start; // 短い静止は区間の先頭から再生する
  if (move_abs - run_start_abs >= REPLAY_LEADIN_MS) {
    // 動き出しの REPLAY_LEADIN_MS 手前以降で、最も古い行を探す
    uint32_t target = move_abs - REPLAY_LEADIN_MS;
    uint8_t oldest = (uint8_t)((head + REPLAY_LEADIN_SLOTS - count) % REPLAY_LEADIN_SLOTS);
    resume = replay_leadin[oldest];
    for (uint8_t i = 0; i < count; i++) {
      uint8_t k = (uint8_t)((oldest + i) % REPLAY_LEADIN_SLOTS);
      if (replay_leadin[k].abs_ms >= target) {
        resume = replay_leadin[k];
        break;
      }
    }
  }

  // 途中のヘッダをまたいで戻る場合は、巻き戻し先の列マップを読み直す。
  if (resume.header_pos != replay_header_pos) {
    if (!replayFileStatic.seek(resume.header_pos) || replayFileStatic.fgets(line, sizeof(line)) <= 0) {
      replay_file_bad = good_sd() ? REPLAY_BAD_FILE : REPLAY_BAD_NOSD;
      return false;
    }
    replay_parse_header(line, resume.header_pos);
  }
  if (!replayFileStatic.seek(resume.pos)) {
    replay_file_bad = good_sd() ? REPLAY_BAD_FILE : REPLAY_BAD_NOSD;
    return false;
  }
  // 飛ばした分だけ再生タイムラインを詰める
  replay_skipped_ms += resume.abs_ms - run_start_abs;
  // 動き出しまでは静止していても再生する（助走区間）
  replay_leadin_until_abs = move_abs;
  return true;
}


// リングバッファの空きスロットを埋められるだけ埋める（Core1 で実行）。
// パースに失敗した行は読み飛ばして次へ進む（旧実装のような無限ループにはならない）。
void load_replay() {
  ASSERT_SD_CORE1("load_replay");
  if (replay_eof) return;
  // ★ 開いていない（再生の途中で SD を掴み直して reset_open_files_before_reinit() が閉じた）なら、黙って戻らずに
  //   末尾として知らせる（2026-11-14、BUG-121）。以前は EOF も異常も立てずに戻り、Core0 は残りを再生し切ったあと
  //   新しい行も EOF も来ないまま地図が止まった。SD が使えれば Core0 のループ再生が先頭から開き直し、
  //   使えなければ「SD が無い」で再生をやめる（gnss_loop の replay_file_bad）。
  if (!replayFileStatic.isOpen()) {
    if (!good_sd()) replay_file_bad = REPLAY_BAD_NOSD;
    replay_eof = true;
    return;
  }

  char line[320];

  while (replay_free_slots() > 0) {
    uint32_t line_pos = (uint32_t)replayFileStatic.position();  // 静止区間の巻き戻しに使う
    int n = replayFileStatic.fgets(line, sizeof(line));
    if (n <= 0) {
      // ファイル末尾。Core0 側が残りを再生し終えたら init_replay() でループ再生する。
      // ★ 読めなかったのが SD の異常（抜けた）なら、末尾ではなく「SD が無い」で再生をやめる（BUG-121）
      if (!good_sd()) replay_file_bad = REPLAY_BAD_NOSD;
      replay_eof = true;
      return;
    }

    // --- 時刻（必須） ---
    // 同じ分に再起動したとき、旧形式の CSV に新しいヘッダが追記されることがある。
    if (strncmp(line, "latitude,", 9) == 0) {
      replay_parse_header(line, line_pos);
      continue;
    }
    char buf[24];
    if (!replay_get_field(line, replay_col[RCOL_TIME], buf, sizeof(buf))) continue;
    uint32_t tod_ms;
    int hh, mm, ss, cc;
    if (!replay_parse_time(buf, &tod_ms, &hh, &mm, &ss, &cc)) continue;

    // 日跨ぎ補正: 時刻が前の行より大きく戻ったら 1 日進んだとみなす
    if (replay_t0_valid && tod_ms + 60000UL < replay_prev_ms) {
      replay_day_offset_ms += 86400000UL;
    }
    replay_prev_ms = tod_ms;
    if (!replay_t0_valid) {
      replay_csv_t0_ms = tod_ms;
      replay_t0_valid = true;
    }
    uint32_t abs_ms = tod_ms + replay_day_offset_ms;
    if (abs_ms < replay_csv_t0_ms) continue;  // 念のための保険

    // --- 対地速度（PLAY FLIGHT ONLY の判定に使う） ---
    float gs_val;
    bool has_gs = replay_get_float(line, RCOL_GS, &gs_val);

    // PLAY FLIGHT ONLY: 静止（GS が閾値以下）の区間の先頭に来たら、
    // 区間の長さを先読みして「飛ばすか / そのまま再生するか」を決める。
    // 助走区間（動き出し直前の REPLAY_LEADIN_MS）の中にいる間は判定しない。
    // gs 列を持たない CSV は判定できないので全行再生する。
    if (replay_flight_only && has_gs && gs_val <= REPLAY_MIN_GS &&
        abs_ms >= replay_leadin_until_abs) {
      if (!replay_handle_stationary_run(line_pos, abs_ms)) {
        replay_eof = true;   // 静止のままファイル末尾に到達
        return;
      }
      continue;  // ファイル位置は seek で調整済み。次の行から読み直す。
    }

    // --- 緯度経度（必須） ---
    // 緯度経度は float では精度が足りないので atof() の double をそのまま使う
    double dlat, dlon;
    if (!replay_get_field(line, replay_col[RCOL_LAT], buf, sizeof(buf))) continue;
    dlat = atof(buf);
    if (!replay_get_field(line, replay_col[RCOL_LON], buf, sizeof(buf))) continue;
    dlon = atof(buf);
    if (dlat < -90.0 || dlat > 90.0 || dlon < -180.0 || dlon > 180.0) continue;

    // --- スロットに書き込む ---
    volatile ReplayRow* row = &replay_rows[replay_head];
    row->have = 0;
    row->lat = dlat;
    row->lon = dlon;
    // スキップした静止区間の長さを差し引いた再生時刻
    row->t_ms = (abs_ms - replay_csv_t0_ms) - replay_skipped_ms;
    row->hour = hh; row->minute = mm; row->second = ss; row->centisecond = cc;

    float v;
    if (has_gs)                                   { row->gs = gs_val; row->have |= RHAVE_GS; }
    else                                          { row->gs = 0; }
    if (replay_get_float(line, RCOL_TTRACK, &v)) { row->ttrack = v; row->have |= RHAVE_TTRACK; }
    else                                          { row->ttrack = 0; }
    if (replay_get_float(line, RCOL_GNSSALT, &v))    { row->gnss_altitude = v;    row->have |= RHAVE_GNSSALT; }
    else                                          { row->gnss_altitude = 0; }
    if (replay_get_float(line, RCOL_KFALT, &v))  { row->kf_altitude = v; row->have |= RHAVE_KFALT; }
    else                                          { row->kf_altitude = 0; }
    if (replay_get_float(line, RCOL_KFVS, &v))   { row->kf_vspeed = v;   row->have |= RHAVE_KFVS; }
    else                                          { row->kf_vspeed = 0; }
    if (replay_get_float(line, RCOL_PRESS, &v))  { row->pressure = v;    row->have |= RHAVE_PRESS; }
    else                                          { row->pressure = 0; }
    if (replay_get_float(line, RCOL_VOLT, &v))   { row->voltage = v;     row->have |= RHAVE_VOLT; }
    else                                          { row->voltage = 0; }
    if (replay_get_float(line, RCOL_NUMSAT, &v)) { row->numsat = (int)v; row->have |= RHAVE_NUMSAT; }
    else                                          { row->numsat = 0; }

    // --- 日付（あれば） ---
    int yy = 0, mo = 0, dd = 0;
    if (replay_get_field(line, replay_col[RCOL_DATE], buf, sizeof(buf)) &&
        replay_parse_date(buf, &yy, &mo, &dd)) {
      row->year = yy; row->month = mo; row->day = dd;
      row->have |= RHAVE_DATE;
    } else {
      row->year = 0; row->month = 0; row->day = 0;
    }

    // --- 姿勢 ---
    row->roll = 0.0f; row->pitch = 0.0f; row->yaw = 0.0f;
    row->pitch_avg = 0.0f; row->roll_trim = 0.0f; row->yaw_acc95 = 0.0f;
    row->wind_mps = 0.0f; row->wind_dir = 0.0f;

    if (replay_col[RCOL_ROLL] >= 0) {
      float roll_v, pitch_v, yaw_v, acc_v, wspd_v, wdir_v;
      // roll と pitch が両方読めた行だけを「姿勢あり」とする。
      // ESKF が未収束だった区間は空欄で入っているので、そこは姿勢なし。
      if (replay_get_float(line, RCOL_ROLL,  &roll_v) &&
          replay_get_float(line, RCOL_PITCH, &pitch_v)) {
        row->roll  = roll_v;
        row->pitch = pitch_v;
        row->have |= RHAVE_ATT;
      }
      if (replay_get_float(line, RCOL_YAW,    &yaw_v) &&
          replay_get_float(line, RCOL_YAWACC, &acc_v)) {
        row->yaw       = yaw_v;
        row->yaw_acc95 = acc_v;
        row->have |= RHAVE_ATT_YAW;
      }
      if (replay_get_float(line, RCOL_PAVG,  &v)) { row->pitch_avg = v; row->have |= RHAVE_ATT_AVG; }
      if (replay_get_float(line, RCOL_RTRIM, &v)) { row->roll_trim = v; row->have |= RHAVE_ATT_TRIM; }
      if (replay_get_float(line, RCOL_WSPD, &wspd_v) &&
          replay_get_float(line, RCOL_WDIR, &wdir_v)) {
        row->wind_mps = wspd_v;
        row->wind_dir = wdir_v;
        row->have |= RHAVE_ATT_WIND;
      }
    }

    // --- 推定 IAS* と大きい枠の中身（列の無い古い CSV は -1 のまま。ias.cpp が今までどおり出す）---
    row->ias = 0.0f;
    row->alpha_avg = 0.0f;
    row->hdr = -1;
    if (replay_get_float(line, RCOL_IAS, &v)) { row->ias = v; row->have |= RHAVE_IAS; }
    if (replay_get_float(line, RCOL_ALPHA, &v) && isfinite(v)) { row->alpha_avg = v; row->have |= RHAVE_ALPHA; }
    if (replay_get_float(line, RCOL_HDR, &v) && v >= 0.0f && v < 100.0f) row->hdr = (int8_t)(v + 0.5f);

    // 内容を書き終えてから head を進める（Core0 が中途半端な行を読まないようにする）
    replay_head = (replay_head + 1) & (REPLAY_BUF_SIZE - 1);
  }
}

// ===== リプレイ選択画面のファイル一覧 =====
char replayfiles[REPLAY_LIST_ROWS][32];  // 現在表示中のCSVファイル名
int  replayfiles_size[REPLAY_LIST_ROWS]; // 対応するファイルサイズ [byte]
// どちらも Core1 の browse_replay_files() が書き、Core0 がメニュー表示・項目判定で読むため volatile
volatile int  replayfiles_count = 0;     // replayfiles[] に入っている件数
volatile int  replayfiles_total = 0;     // SD ルート上の対象CSVの総数

extern volatile bool loading_replaylist;

// ファイル名が拡張子 .csv（大小無視）で終わるか。
static bool has_csv_ext(const char* name) {
  size_t len = strlen(name);
  if (len < 5) return false;  // "x.csv" が最短
  const char* ext = name + len - 4;
  return (ext[0] == '.' &&
          (ext[1] == 'c' || ext[1] == 'C') &&
          (ext[2] == 's' || ext[2] == 'S') &&
          (ext[3] == 'v' || ext[3] == 'V'));
}

// リプレイ対象の CSV か判定する。
// ★ 走査するのは data/ と received/ だけで、設定ファイルはルートにしか無い。
//   そのため**除外リストが要らない**（以前はルートを走査していたので、
//   ルートに CSV を足すたびに除外リストへ追記する必要があった）。
static bool is_replay_candidate(const char* name) {
  if (name[0] == '.') return false;                 // macOS の ._ ファイル等
  return has_csv_ext(name);
}

// 名前が日付（YYYY-MM-DD）で始まるか。飛行 CSV・受信ログ（YYYY-MM-DD_HHMM.csv）と大会ログ（..._fused.csv）はみな当てはまる。
static bool replay_name_dated(const char* s) {
  for (int i = 0; i < 10; i++) {
    const char c = s[i];
    if (i == 4 || i == 7) { if (c != '-') return false; }
    else if (c < '0' || c > '9') return false;
  }
  return true;
}

// 一覧の並び。a が b より上なら負、下なら正。
//   日付で始まる名前が先で、その中は名前の降順（YYYY-MM-DD_HHMM は文字の順が時刻の順なので、新しいものが上）。
//   日付で始まらない名前（人が付けた名前）はその下に名前の昇順。同じ名前は FAT では作れないが、念のため全順序にしておく。
static int replay_order_cmp(const char* a, const char* b) {
  const bool da = replay_name_dated(a), db = replay_name_dated(b);
  if (da != db) return da ? -1 : 1;
  int c = strcasecmp(a, b);
  if (c == 0) c = strcmp(a, b);
  return da ? -c : c;
}

// 1 回ディレクトリを読み、並びで after より下（after が nullptr なら全部）の名前のうち上から want 件を
// replayfiles[] へ並びの順に入れる。戻り値はフォルダが開けたか。*total には対象の CSV の総数。
// ★ 覚えるのは replayfiles[] の REPLAY_LIST_ROWS 件だけ（件数が増えても RAM を使わない）。
static bool replay_scan_page(const char* after, int want, int* total) {
  replayfiles_count = 0;
  *total = 0;
  if (want > REPLAY_LIST_ROWS) want = REPLAY_LIST_ROWS;

  // 再生元フォルダ。received/ がまだ無い機体（一度も受信していない）は
  // ここで開けないので、素直に「0 件」の空一覧になる。
  FsFile root = SD.open(replay_source_dir());
  if (!root || !root.isDirectory()) {
    DEBUGW_PLN(20260731, "REPLAY: failed to open source dir");
    if (root) root.close();
    return false;
  }

  int count = 0;
  while (true) {
    FsFile entry = root.openNextFile();
    if (!entry) break;

    char name[32];
    // ※ SdFat 2.3.1 の getName() は失敗時やバッファ不足時に name[0] = '\0' を設定して 0 を返す
    entry.getName(name, sizeof(name));
    bool isdir = entry.isDirectory();
    uint32_t fsize = isdir ? 0 : entry.size();
    entry.close();

    if (isdir || !is_replay_candidate(name)) continue;
    (*total)++;
    if (after && replay_order_cmp(name, after) <= 0) continue;   // 前のページまでに出した分

    // 並びの順に差し込む（入りきらなければいちばん下を落とす）
    int pos = count;
    while (pos > 0 && replay_order_cmp(name, replayfiles[pos - 1]) < 0) pos--;
    if (pos >= want) continue;
    const int last = (count < want) ? count : want - 1;
    for (int i = last; i > pos; i--) {
      memcpy(replayfiles[i], replayfiles[i - 1], sizeof(replayfiles[i]));
      replayfiles_size[i] = replayfiles_size[i - 1];
    }
    strlcpy(replayfiles[pos], name, sizeof(replayfiles[pos]));
    replayfiles_size[pos] = (int)fsize;
    if (count < want) count++;
  }
  root.close();
  replayfiles_count = count;
  return true;
}

// 前に読んだページ（replayfiles[] の中身）の始まりの通し番号と再生元。-1 = 無い（中身を信用しない）。
static int  replay_loaded_start = -1;
static bool replay_loaded_received = false;

// 再生元フォルダのリプレイ対象CSVを列挙し replayfiles[] に格納する（Core1 で実行）。
// start_index: 対象CSVの通し番号（0始まり）のうち、どこから格納するか。
// 戻り値: 1 件以上格納できたら true。フォルダは対象外。
//
// ★ 並びは**新しいファイルが上**（2026-11-25〜。replay_order_cmp()）。名前の日付（記録を始めた JST の時刻）で決め、
//   SD の更新日時は見ない（時刻を知らずに書いたファイルは 1980 年になるため）。
//   それまでは openNextFile が返す順（SD へ書かれた順）で、新しいファイルがいちばん下だった。
// ★ 全部の名前を覚えて並べ替えるのではなく、「前のページの最後の名前より下で、上から 20 件」をそのつど読み直す。
//   ページはふつう前から順に開く（短押しは次へだけ）ので 1 ページ 1 回の走査で済む。
//   前のページが手元に無い所へ飛んだときは、先頭から 20 件ずつ読み飛ばす（そのぶん遅いが並びは同じ）。
bool browse_replay_files(int start_index) {
  if (start_index < 0) start_index = 0;

  // 前のページの中に、今度のページの 1 つ上の名前があればそれを境にする（ふつうの「次のページ」はここ）
  char after[32] = "";
  int skip = start_index;
  const int prev_start = replay_loaded_start;
  if (start_index > 0 && prev_start >= 0 && replay_loaded_received == replay_from_received &&
      start_index > prev_start && start_index - prev_start <= replayfiles_count) {
    strlcpy(after, replayfiles[start_index - prev_start - 1], sizeof(after));
    skip = 0;
  }
  replay_loaded_start = -1;   // ここから先は書き換え途中

  int total = 0;
  bool ok = true;
  // 境の名前が無ければ、先頭から 20 件ずつ読み飛ばして境を作る
  while (ok && skip > 0) {
    const int n = (skip < REPLAY_LIST_ROWS) ? skip : REPLAY_LIST_ROWS;
    ok = replay_scan_page(after[0] ? after : nullptr, n, &total);
    if (!ok || replayfiles_count < n) { replayfiles_count = 0; break; }   // そこまで件数が無い
    strlcpy(after, replayfiles[n - 1], sizeof(after));
    skip -= n;
  }
  if (ok && skip == 0) ok = replay_scan_page(after[0] ? after : nullptr, REPLAY_LIST_ROWS, &total);

  for (int i = replayfiles_count; i < REPLAY_LIST_ROWS; i++) {
    replayfiles[i][0] = '\0';
    replayfiles_size[i] = 0;
  }
  replayfiles_total = ok ? total : 0;
  if (!ok) replayfiles_count = 0;
  if (ok) { replay_loaded_start = start_index; replay_loaded_received = replay_from_received; }

  DEBUG_P(20260731, "REPLAY files total: ");
  DEBUG_PLN(20260731, replayfiles_total);
  loading_replaylist = false;
  return replayfiles_count > 0;
}


// ===== REPLAY/DEMO 画面の項目モデル =====
// 一覧の通し番号（index）は次の並びになっている（番号は mysd.h の REPLAY_IDX_*）:
//   0     : OFF（リプレイもデモも止めて通常の GNSS へ）
//   1..6  : DEMO: 地点（BIWAKO … OSAKA。選ぶとその地点でデモ飛行を始める）
//   7     : PLAY FLIGHT ONLY: YES/NO（トグル）
//   8     : PLAY SPEED: x1/x2/x??（トグル）
//   9     : SOURCE: FLIGHT/RECEIVED（トグル）
//   REPLAY_FIXED_COUNT .. +replayfiles_total-1 : 再生元フォルダ内の CSV
//   REPLAY_FIXED_COUNT + replayfiles_total     : Return
// ★ 固定項目は**常にこの 10 個だけ**。大会データもただの CSV として一覧に並ぶ。
//   描画側もボタン処理側もこのモデルを共有する。
// ★ デモの行はリプレイの設定（FLIGHT ONLY / SPEED / SOURCE）より上に置く。
//   リプレイの設定はファイルの一覧のすぐ上にあるほうが、どれに効くのか分かりやすい。
//   デモとリプレイは同時に使えないので、どちらを選んでももう片方は止まる（.ino の startDemo / startReplay）。
static_assert(REPLAY_DEMO_ROWS == DEMO_SITE_COUNT - 1,
              "REPLAY_DEMO_ROWS (settings.h) must match the demo sites in gnss.h");

// 通し番号がデモの行なら、その地点（demo_site_t の値。1〜）を返す。デモの行でなければ 0（DEMO_OFF）。
int replay_menu_demo_site(int index) {
  if (index < REPLAY_IDX_DEMO_FIRST || index >= REPLAY_IDX_DEMO_FIRST + REPLAY_DEMO_ROWS) return DEMO_OFF;
  return DEMO_OFF + 1 + (index - REPLAY_IDX_DEMO_FIRST);
}

// 一覧の総項目数（固定項目 + ファイル数 + Return）。
int replay_menu_total_items() {
  return REPLAY_FIXED_COUNT + replayfiles_total + 1;
}

// 通し番号が属するページ番号（0始まり）。
int replay_menu_page_of(int index) {
  if (index < 0) return 0;
  return index / REPLAY_LIST_ROWS;
}

// 総ページ数。
int replay_menu_page_count() {
  int total = replay_menu_total_items();
  return (total <= 0) ? 1 : ((total - 1) / REPLAY_LIST_ROWS) + 1;
}

// そのページを描画するために browse_replay_files() に渡すべき「ファイルの開始通し番号」。
// ページ 0 は先頭に固定項目が入る分だけファイルの開始位置が手前にずれる。
int replay_menu_file_start_for_page(int page) {
  int start = page * REPLAY_LIST_ROWS - REPLAY_FIXED_COUNT;
  return (start < 0) ? 0 : start;
}

// 通し番号 index の項目種別を返し、表示用ラベル（ファイルなら実ファイル名）を label に格納する。
// filesize には該当ファイルのサイズ [byte] を返す（ファイル以外は 0）。
// page: 現在 replayfiles[] に読み込まれているページ番号。
ReplayItemType replay_menu_item(int index, int page, char* label, size_t labelsize, int* filesize) {
  if (filesize) *filesize = 0;
  if (label && labelsize > 0) label[0] = '\0';

  if (index < 0 || index >= replay_menu_total_items()) return RITEM_NONE;

  if (index == REPLAY_IDX_OFF) { strlcpy(label, "OFF (Normal GNSS)", labelsize); return RITEM_OFF; }
  const int site = replay_menu_demo_site(index);
  if (site != DEMO_OFF) {
    snprintf(label, labelsize, "DEMO: %s", get_demo_site_name((demo_site_t)site));
    return RITEM_DEMO;
  }
  if (index == REPLAY_IDX_FLIGHTONLY) {
    snprintf(label, labelsize, "PLAY FLIGHT ONLY: %s", replay_flight_only ? "YES" : "NO");
    return RITEM_FLIGHTONLY;
  }
  if (index == REPLAY_IDX_SPEED) {
    snprintf(label, labelsize, "PLAY SPEED: x%d", replay_speed);
    return RITEM_SPEED;
  }
  if (index == REPLAY_IDX_SOURCE) {
    snprintf(label, labelsize, "SOURCE: %s",
             replay_from_received ? "RECEIVED (radio)" : "FLIGHT (own)");
    return RITEM_SOURCE;
  }

  const int fixed = REPLAY_FIXED_COUNT;
  if (index == fixed + replayfiles_total) {
    strlcpy(label, "Return", labelsize);
    return RITEM_RETURN;
  }

  // ファイル項目: 現在読み込まれているページ内の何番目かを求める
  int local = (index - fixed) - replay_menu_file_start_for_page(page);
  if (local < 0 || local >= replayfiles_count) return RITEM_NONE;  // 別ページ = 未読み込み
  strlcpy(label, replayfiles[local], labelsize);
  if (filesize) *filesize = replayfiles_size[local];
  return RITEM_FILE;
}


// ===== SD ブラウザ用変数 =====
char sdfiles[20][32];  // 現在のページに表示するファイル/フォルダ名（最大20エントリ）。フォルダは先頭に'/'を付与
int sdfiles_size[20];  // 対応するファイルのサイズ（バイト）。フォルダは 0
volatile int max_page = -1;  // SD ルートの総ファイル数から計算した最大ページ番号（0-based）
                             // Core1 の browse_sd() が書き、Core0 が表示・ページ送りで読むため volatile

extern volatile bool loading_sddetail;  // 実体は display_tft.cpp（volatile）。Core1 が false にして Core0 が読む

// SD カードのルートディレクトリをページ単位で列挙し sdfiles[] に格納する。
// page: 0-based のページ番号。1 ページあたり最大 20 エントリ。
// 戻り値: エントリが 1 件以上あれば true、ゼロまたはエラーなら false。
// - 隠しファイル（'.'または"/."で始まるもの）はスキップする（macOS の ._ ファイル除外）。
// - フォルダは名前の先頭に '/' を付けて区別する。
// - 処理完了後に loading_sddetail=false をセットし、表示側に完了を通知する。
bool browse_sd(int page) {
    // Input validation
    // ★ 早く抜けるときも loading_sddetail を落とす（画面が "loading..." のまま戻らなくなる。2026-11-10 まで）
    if (page < 0) {
        DEBUGW_PLN(20250508,"Invalid page number");
        loading_sddetail = false;
        return false;
    }

    // Clear the array
    for (int i = 0; i < 20; i++) {
        sdfiles[i][0] = '\0';
        sdfiles_size[i] = 0;
    }


    FsFile root = SD.open("/");
    if (!root || !root.isDirectory()) {
        DEBUGW_PLN(20250508,"Failed to open root directory");

        if (root) root.close();
        max_page = 0;
        loading_sddetail = false;   // 一覧は上で空にしてあるので、空の 1 ページとして出す
        return false;
    }

    int count = 0;          // Total files/folders processed
    int matched = 0;        // Entries stored in sdfiles
    int total_valid = 0;    // Total non-hidden files/folders

    // Process all entries
    while (true) {
        FsFile entry = root.openNextFile();
        if (!entry) break;

        // Skip hidden files and macOS-specific files starting with "." or "/."
        char name[32];
        entry.getName(name, 32);
        if (name[0] == '.' || (name[0] == '/' && name[1] == '.')) {
            entry.close();
            continue;
        }

        // Count valid entries for max_page calculation
        total_valid++;

        // Store entries for the requested page
        if (count >= page * 20 && matched < 20) {
            char* target = sdfiles[matched];
            
            if (entry.isDirectory()) {
                target[0] = '/';
                strlcpy(target + 1, name, 31); // Leave space for prefix
            } else {
                strlcpy(target, name, 32);
                sdfiles_size[matched] = entry.size();
            }

            // Ensure truncation at 60 chars (including prefix for folders)
            if (strlen(target) > 30) {
                target[30] = '\0';
            }

            matched++;
        }
        
        count++;
        entry.close();
    }

    root.close();

    // Calculate and store maximum page number (0-based)
    max_page = total_valid > 0 ? (total_valid - 1) / 20 : 0;

    // Print results for debugging
    for (int i = 0; i < matched; i++) {
        DEBUG_PLN(20250508,sdfiles[i]);
    }
    DEBUG_P(20250508,"Max page: ");
    DEBUG_PLN(20250508,max_page);
    loading_sddetail = false;
    return matched > 0; // Return true if any entries were found
}




// SdFat ライブラリのファイルタイムスタンプコールバック関数。
// setup_sd() 内で SdFile::dateTimeCallback(dateTime) として登録しておくと、
// ファイル作成・更新時にこの関数が呼ばれて FAT タイムスタンプが書き込まれる。
// fileyear 等は saveCSV() 内で GNSS 時刻が最初に取得された瞬間に初期化される。
// ★ 日時が決まる前（GNSS の時刻が来る前・受信機で自機の CSV をまだ書いていない）は 2020-01-01 00:00 を返す
//   （生 IMU ログの nofix ファイルと同じ固定値）。2026-11-10 までは 0 年 0 月 0 日をそのまま FAT_DATE に通しており、
//   1980 年より前は表せないので回り込んだ日付（2092 年など）が log.txt や received/*.csv に付いていた。
void dateTime(uint16_t* date, uint16_t* time) {
 if (fileyear < 1980) {
   *date = FAT_DATE(2020, 1, 1);
   *time = FAT_TIME(0, 0, 0);
   return;
 }
 // return date using FAT_DATE macro to format fields
 *date = FAT_DATE(fileyear, filemonth, fileday);
 // return time using FAT_TIME macro to format fields
 *time = FAT_TIME(filehour, fileminute, filesecond);
}










// SD の状態に応じて 10秒クールダウン付きで setup_sd(1) による回復を試みる。
// 複数の SD 操作関数から共通で呼ぶヘルパー。
// ケース1: 未初期化かつエラーなし（起動直後に setup_sd が失敗した状態）→ 即時リトライ
// ケース2: sdError 中 → 10秒ごとにリトライ
// どちらも lasttrytime_sd でクールダウンを管理する。
// load_settings=false にすることで、復旧時に設定値（scaleindex 等）を上書きしない。
static void try_sd_recovery() {

  // ★ 動いている間にカードが抜かれたら SD の異常にする（2026-11-14、BUG-119）。SD_DETECT が 300ms 続けて
  //   HIGH（未挿入）なら。以前は見ておらず、抜いても good_sd() が true のまま（ヘッダーの SD が緑・本番前チェックも
  //   通る・送信機の status に SD の異常が立たない）で、挿し直しても掴み直さなかった。
  //   一度でも LOW（挿入）を見てからに限る（検出スイッチが効いていない基板で、使えている SD を止めないため）。
  {
    static bool     s_sd_seen_in  = false;
    static uint32_t s_sd_out_since = 0;
    if (digitalRead(SD_DETECT) == LOW) {
      s_sd_seen_in   = true;
      s_sd_out_since = 0;
    } else if (s_sd_seen_in) {
      const uint32_t t = millis();
      if (s_sd_out_since == 0) s_sd_out_since = t ? t : 1;
      else if (t - s_sd_out_since >= 300 && sdInitialized && !sdError) sdError = true;
    }
  }

  // SD カードが物理的に挿入されていない場合はリトライしない
  if (digitalRead(SD_DETECT)){
    DEBUG_PLN(20250508,"SD card not detected. Skipping SD recovery.");
    return;
  }

  if (!sdInitialized && !sdError) {
    if (millis() - lasttrytime_sd > 10000) {
      lasttrytime_sd = millis();
      setup_sd(1, false);  // 復旧時は設定を再読み込みしない（ユーザー操作中の設定値を保護）
    }
  } else if (sdError) {
    if (millis() - lasttrytime_sd > 10000) {
      lasttrytime_sd = millis();
      setup_sd(1, false);  // 復旧時は設定を再読み込みしない（ユーザー操作中の設定値を保護）
    }
  }

}

// SD カードが正常に使用できる状態かどうかを返す。
// sdInitialized（初期化成功）かつ sdError（書き込みエラーなし）の両方が満たされているとき true。
// sdError 中は try_sd_recovery() で回復を試み、10秒ごとにリトライする。
// 開いたままのファイルへの書き込み・flush が失敗した（2026-11-14、BUG-119）。SD の異常として扱い、
// try_sd_recovery() に 10 秒ごとに掴み直させる。以前は SD.open() の失敗しか数えておらず、開いたあとにカードが
// 壊れた・抜けたときは good_sd() が true のまま、ヘッダーの SD も緑で、再起動するまで記録が戻らなかった。
// （Core1 だけが呼ぶ。SD を触るのは Core1 だけ）
void sd_note_write_error() {
  sdError = true;
}

bool good_sd(){

  // SD リカバリ（setup_sd 再呼出し）は Core1 でのみ実行する。
  // Core0 から try_sd_recovery() を呼ぶと SDIO バスを両コアが同時にアクセスし、
  // バスハングでフリーズする原因になる。
  if (get_core_num() == 1) {
    try_sd_recovery();
  }
  return sdInitialized && !sdError;
}


// log.txt に「起動からの経過秒:テキスト」の形式で 1 行追記する。
// good_sd() で回復チェックも兼ねて使用可否を確認する。
// 書き込み失敗時は sdError=true にして以降の書き込みを無効化する。
//
// SD.open()/close() を毎回呼ぶのではなく、静的 FsFile を使い回すことで
// open/close 時のSDIOハングリスクを最小化する。書き込み後は flush() で反映する。
static FsFile logFileStatic;  // セッション中開きっぱなし。SDエラー時のみ close。

void log_sd(const char* text){
  ASSERT_SD_CORE1("log_sd");
  // 意図して直さない（2026-11-14 の監査）: PC 接続中も log.txt に書く（つないだ・外したの記録）。転送（PONS:GET）も Core1 のタスクなので順に動き、書きかけを送ることはない（大きさが一覧より増えるだけ）
  if (!good_sd()) {
    if (logFileStatic.isOpen()) logFileStatic.close();  // SDエラー時はファイルをリセット
    return;
  }

  // ファイルが未オープンの場合のみ open する（毎回 open/close しない）
  if (!logFileStatic.isOpen()) {
    logFileStatic = SD.open(LOGFILE_NAME, FILE_WRITE);
  }
  if(!logFileStatic){
    DEBUGW_PLN(20250508,"ERR LOG. SD FAIL");
    sdError = true;
    return;
  }

  // 本文 256 バイト（log_sdf() とキューの logSdfArgs と同じ）＋ 先頭の "<起動秒>:"（最大 11 文字）。
  // ★ 2026-11-10 までは 128 バイトで、log_sdf() で 256 バイトまで組み立てた行の後ろが切れていた
  //   （SD INIT の失敗の内訳は最大 160 文字）。100 だったころは 60 秒ごとのセンサーレート行も切れていた。
  char logtext[256 + 16];   // array to hold the result.
  snprintf(logtext, sizeof(logtext), "%d:%s",(int)(millis()/1000),text);
  logFileStatic.println(logtext);
  // close() の代わりに flush() でデータを確定する。失敗したら SD の異常（BUG-119。sd_note_write_error）
  if (!logFileStatic.sync() || logFileStatic.getWriteError()) sd_note_write_error();   // sync() = flush() の成否を返す版
}


// printf 書式でフォーマットした文字列を log.txt に追記する。
// 内部で vsnprintf によりバッファに文字列化してから log_sd() を呼ぶ。最大 256 バイト。
void log_sdf(const char* format, ...){
  char buffer[256]; // Temporary buffer for formatted text
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  return log_sd(buffer);
}

// GNSS の飛行データを CSV ファイルに 1 行追記するフライトログ関数。
// 列: latitude, longitude, gs(m/s), TrueTrack(°), GNSS_Altitude(m), KF_Altitude(m), KF_Vspeed(m/s), pressure, date, time
// GNSS_Altitude は GNSS(NAV-PVT hMSL)が返す MSL 高度。KF_Altitude（気圧+GNSS融合のKF推定値）とは別物。
//
// ファイル名は最初に GNSS 時刻が取得された瞬間に確定し、
// 以降は同じファイルに追記し続ける（例: 2025-05-08_1230.csv）。
// ヘッダ行は headerWritten フラグで 1 回だけ書く。
// SD エラー時は 10 秒ごとに setup_sd(1) でリトライを試みる。
//
// SD.open()/close() を毎回呼ぶのではなく、静的 FsFile を使い回すことで
// open/close 時のSDIOハングリスクを最小化する。書き込み後は flush() で反映する。
// （実体は init_replay() から flush するためファイル前方で定義してある）

// ============================================================
//  受信ログ（received/）
//    自機のフライト CSV とは別ファイル・別ハンドル。
//    received/ は「無線で得た情報」だけを置く場所なので自機 GNSS は混ぜない。
//    列は自機 CSV と共通の 12 列＋姿勢・風 8 列を持ち、さらに rssi/seq/age_ms と
//    own_lat/own_lon/dist_m/slot を記録する。
//    **機体の SD が死んでもボート側のログで ESKF の解析ができる**。
//    揃えてあるので既存のリプレイ機能と解析ツールがそのまま使える（docs/pons_link.md §5）。
// ============================================================
static FsFile rxcsvFile;
static bool   rxHeaderWritten = false;
static int    rxfileyear = 0, rxfilemonth, rxfileday, rxfilehour, rxfileminute;

// 飛行 CSV と received/ で**共通の 12 列**を書く（latitude 〜 time）。行末は書かない。
// ★★ **列の並びを 2 か所に手書きしないこと。** received/ は「飛行 CSV と同じ並び ＋
//   末尾に rssi/seq/age_ms と姿勢・風」という約束で（docs/pons_link.md §5）、
//   リプレイは**列名で**解釈する。片方だけ並べ替えると、受信ログの再生で
//   その列だけが静かに別の意味になる。
static void csv_write_common(FsFile &f, const Task &tk) {
  const auto& a = tk.saveCsvArgs;
  const bool is_rx = (tk.type == TASK_SAVE_RXCSV);

  f.print(a.latitude, 6);      f.print(",");
  f.print(a.longitude, 6);     f.print(",");
  f.print(a.gs, 1);            f.print(",");
  f.print(a.ttrack);           f.print(",");

  // GNSS 高度: 受信ログでは回転枠 4 を受けるまで空欄（受け始めの 0m や途切れ時の古い値を防止）
  if (!is_rx || (a.have & RHAVE_GNSSALT)) f.print(a.gnss_altitude, 2);
  f.print(",");

  if (!is_rx || (a.have & RHAVE_KFALT)) f.print(a.kf_altitude, 2);
  f.print(",");                              // KF 推定高度 [m]（気圧基準）
  if (!is_rx || (a.have & RHAVE_KFVS)) f.print(a.kf_vspeed, 2);
  f.print(",");                              // KF 推定上昇率 [m/s]

  // 気圧: 受信ログでは回転枠 6 を受けるまで空欄（0.00hPa を防止）
  if (!is_rx || (a.have & RHAVE_PRESS)) f.print(a.pressure, 2);
  f.print(",");

  // リプレイ時の電池表示に使う。測れなかったとき（NAN）は 0 ではなく空欄にする
  // （SW OFF のまま USB で動いていた。0.00 と書くと「電池切れだった」と読めてしまう）。
  // 空欄ならリプレイは RHAVE_VOLT を立てない（replay_get_float）。
  // ★ 受信ログは 3 桁。% から戻した電圧（createSaveRxCsvTask）は 7.5mV 刻みなので、2 桁（10mV）に丸めると
  //   リプレイで隣の % に化けることがある。
  if (!isnan(a.voltage)) f.print(a.voltage, is_rx ? 3 : 2);
  f.print(",");

  // 衛星数: 受信ログでは回転枠 3 を受けるまで空欄（0衛星を防止）
  if (!is_rx || (a.have & RHAVE_NUMSAT)) f.print(a.numsat);
  f.print(",");

  char buf[12];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d", a.year, a.month, a.day);
  f.print(buf);                f.print(",");
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d.%02d", a.hour, a.minute, a.second, a.centisecond);
  f.print(buf);
}

// 飛行 CSV と received/ で共通の姿勢・風 8 列（roll,pitch,yaw,pitch_avg,roll_trim,yaw_acc95,wind_mps,wind_dir）を書く。
// ★ 入っていない項目は **0 ではなく空欄**にする。
//   0.00 と書くと「水平だった」「無風だった」と読めてしまい、あとから解析する人が区別できない。
static void csv_write_attitude(FsFile &f, const Task &tk) {
  const auto& a = tk.saveCsvArgs;
  const bool is_rx = (tk.type == TASK_SAVE_RXCSV);
  char line[96];
  char att[36], avg[10], trim[10], wind[20];
  if (a.have & RHAVE_ATT)      snprintf(att,  sizeof(att),  "%.2f,%.2f,%.2f", a.roll, a.pitch, a.yaw);
  else                         snprintf(att,  sizeof(att),  ",,");
  if (a.have & RHAVE_ATT_AVG)  snprintf(avg,  sizeof(avg),  "%.2f", a.pitch_avg);
  else                         avg[0] = '\0';
  if (a.have & RHAVE_ATT_TRIM) snprintf(trim, sizeof(trim), "%.2f", a.roll_trim);
  else                         trim[0] = '\0';
  // ヨー精度はヨーと同じ have ビットに載っている（受信ログは 1 度刻み、自機ログは 0.1 度刻み）
  const bool has_yaw = (a.have & RHAVE_ATT_YAW) != 0;
  if (a.have & RHAVE_ATT_WIND) snprintf(wind, sizeof(wind), "%.2f,%.1f", a.wind_mps, a.wind_dir);
  else                         snprintf(wind, sizeof(wind), ",");
  if (has_yaw) {
    if (is_rx) snprintf(line, sizeof(line), "%s,%s,%s,%.0f,%s", att, avg, trim, a.yaw_acc95, wind);
    else       snprintf(line, sizeof(line), "%s,%s,%s,%.1f,%s", att, avg, trim, a.yaw_acc95, wind);
  } else {
    snprintf(line, sizeof(line), "%s,%s,%s,,%s", att, avg, trim, wind);
  }
  f.print(line);
}

// 推定 IAS* と大きい枠の中身の 2 列（",tas_mps,hdr"。先頭のカンマも書く）。
// ★ 推定 IAS* が無いときは 0 ではなく空欄（csv_write_attitude と同じ理由）。
static void csv_write_ias(FsFile &f, const Task &tk) {
  const auto& a = tk.saveCsvArgs;
  char line[20];
  if (a.have & RHAVE_IAS) snprintf(line, sizeof(line), ",%.1f,%u", a.ias, (unsigned)a.hdr);
  else                    snprintf(line, sizeof(line), ",,%u", (unsigned)a.hdr);
  f.print(line);
}

static void csv_write_alpha(FsFile &f, const Task &tk) {
  f.print(",");
  if (tk.saveCsvArgs.have & RHAVE_ALPHA) f.print(tk.saveCsvArgs.alpha_avg, 2);
}

void saveRxCSV(const Task& tk) {
  ASSERT_SD_CORE1("saveRxCSV");
  if (webserial_connected) return;  // PC接続中はSD読み出し専用に固定
  const auto& a = tk.saveCsvArgs;
  if (!good_sd()) {
    if (rxcsvFile.isOpen()) rxcsvFile.close();   // saveCSV() と同じ（掴み直したあとに開き直す。BUG-119）
    return;
  }

  // ファイル名は最初に受信した時刻で固定する（自機 CSV と同じ流儀）。
  if (rxfileyear == 0 && a.year != 0) {
    rxfileyear = a.year; rxfilemonth = a.month; rxfileday = a.day;
    rxfilehour = a.hour; rxfileminute = a.minute;
  }
  if (rxfileyear == 0) return;          // まだ時刻が取れていない

  if (!rxcsvFile.isOpen()) {
    if (!SD.exists(REPLAY_RECEIVED_DIR)) SD.mkdir(REPLAY_RECEIVED_DIR);
    char fn[48];
    snprintf(fn, sizeof(fn), REPLAY_RECEIVED_DIR "/%04d-%02d-%02d_%02d%02d.csv",
             rxfileyear, rxfilemonth, rxfileday, rxfilehour, rxfileminute);
    if (!SD.exists(fn)) rxHeaderWritten = false;  // 別カードへ差し替えた場合も新規作成時はヘッダを書く
    rxcsvFile = SD.open(fn, FILE_WRITE);
  }
  if (!rxcsvFile) { sd_note_write_error(); return; }   // 開けない＝SD の異常（saveCSV() と同じ。BUG-119）

  if (!rxHeaderWritten) {
    rxcsvFile.println("latitude,longitude,gs,TrueTrack,GNSS_Altitude,KF_Altitude,"
                      "KF_Vspeed,pressure,voltage,numsat,date,time,rssi,seq,age_ms,"
                      "roll,pitch,yaw,pitch_avg,roll_trim,yaw_acc95,wind_mps,wind_dir,"
                      "own_lat,own_lon,dist_m,slot,tas_mps,hdr,sacc_mps,alpha_avg");
    rxHeaderWritten = true;
  }
  // 先頭 12 列は飛行 CSV と同じ並び（csv_write_common が唯一の書き手）。
  csv_write_common(rxcsvFile, tk);  rxcsvFile.print(",");
  rxcsvFile.print(a.rssi);   rxcsvFile.print(",");
  rxcsvFile.print(a.seq);    rxcsvFile.print(",");
  rxcsvFile.print(a.age_ms); rxcsvFile.print(",");
  csv_write_attitude(rxcsvFile, tk); rxcsvFile.print(",");

  // ボート自身の位置と機体までの距離。無いものは 0 ではなく空欄で書く
  //（0.00 と書くと「原点にいた」「同じ場所だった」と読めてしまう）。
  char own[40];
  if (a.own_valid && !isnan(a.dist_m))
    snprintf(own, sizeof(own), "%.6f,%.6f,%.1f", a.own_lat, a.own_lon, a.dist_m);
  else if (a.own_valid)
    snprintf(own, sizeof(own), "%.6f,%.6f,",     a.own_lat, a.own_lon);
  else
    snprintf(own, sizeof(own), ",,");
  rxcsvFile.print(own);
  // 回転枠の番号（2026-10-27〜。分からなければ空欄）
  if (a.slot != 0xFF) snprintf(own, sizeof(own), ",%u", a.slot);
  else                snprintf(own, sizeof(own), ",");
  rxcsvFile.print(own);
  csv_write_ias(rxcsvFile, tk);
  // 機体の sAcc（2026-11-20〜。0.5 m/s 以上は 0.25 刻み、3.50 は「3.50 以上」）。分からなければ空欄
  if (!isnan(a.sacc)) snprintf(own, sizeof(own), ",%.2f", a.sacc);
  else                snprintf(own, sizeof(own), ",");
  rxcsvFile.print(own);
  csv_write_alpha(rxcsvFile, tk);
  rxcsvFile.println();

  // 1Hz でしか来ないので毎回 flush してよい。電源断で末尾を失わないほうが大事。
  if (!rxcsvFile.sync() || rxcsvFile.getWriteError()) sd_note_write_error();   // BUG-119（sync() = flush() の成否を返す版）
}

void saveCSV(const Task& tk) {
  const auto& a = tk.saveCsvArgs;
  ASSERT_SD_CORE1("saveCSV");
  if (webserial_connected) return;  // PC接続中はSD読み出し専用に固定
  // 未初期化・エラー時は good_sd() 内の try_sd_recovery() が10秒クールダウン付きで回復を試みる
  if (!good_sd()) {
    if (csvFileStatic.isOpen()) csvFileStatic.close();  // SDエラー時はファイルをリセット
    return;
  }

  //Run only once.
  if(fileyear == 0 && a.year != 0){
    fileyear = a.year;
    filemonth = a.month;
    fileday = a.day;
    filehour = a.hour;
    fileminute = a.minute;
    filesecond = a.second;
  }
  if (fileyear == 0) return;  // まだ時刻が取れていない

  // ルート直下は設定ファイル専用にしてあるので、飛行 CSV は data/ へ書く。
  char csv_filename[40];
  snprintf(csv_filename, sizeof(csv_filename), REPLAY_FLIGHT_DIR "/%04d-%02d-%02d_%02d%02d.csv",
           fileyear, filemonth, fileday, filehour, fileminute);

  // ファイルが未オープンの場合のみ open する（毎回 open/close しない）
  if (!csvFileStatic.isOpen()) {
    if (!SD.exists(REPLAY_FLIGHT_DIR)) SD.mkdir(REPLAY_FLIGHT_DIR);
    if (!SD.exists(csv_filename)) headerWritten = false;  // 別カードへ差し替えた場合も新規作成時はヘッダを書く
    csvFileStatic = SD.open(csv_filename, FILE_WRITE);
  }

  if (csvFileStatic) {
    if(!headerWritten){
      // lux / backlight に加え、姿勢・風 8 列も飛行 CSV に直接統合して 1 ファイルで完結させる。
      csvFileStatic.println("latitude,longitude,gs,TrueTrack,GNSS_Altitude,KF_Altitude,KF_Vspeed,"
                            "pressure,voltage,numsat,date,time,lux,backlight,"
                            "roll,pitch,yaw,pitch_avg,roll_trim,yaw_acc95,wind_mps,wind_dir,"
                            "tas_mps,hdr,alpha_avg");
      headerWritten = true;
    }

    csv_write_common(csvFileStatic, tk);
    // 照度とバックライト（不具合の検証用）。値が無いとき（センサー無し・v7）は空欄。
    csvFileStatic.print(",");
    if (tk.saveCsvArgs.lux >= 0.0f)  csvFileStatic.print(tk.saveCsvArgs.lux, 1);
    csvFileStatic.print(",");
    if (tk.saveCsvArgs.bl_pct >= 0)  csvFileStatic.print(tk.saveCsvArgs.bl_pct);
    csvFileStatic.print(",");
    csv_write_attitude(csvFileStatic, tk);
    csv_write_ias(csvFileStatic, tk);
    csv_write_alpha(csvFileStatic, tk);
    csvFileStatic.println();

    // flush() は SD への物理書き込みを伴うため消費電力が大きい。
    // 1.5秒に1回だけ flush し、それ以外は SdFat の内部バッファに留めることで消費電力を抑制する。
    // 2Hz×1.5秒 = 3行×約140バイト ≈ 420バイト → 512バイトブロックバッファに収まるため安全。
    { static unsigned long last_flush_ms = 0;
      if (millis() - last_flush_ms >= 1500) {
        TIMING_START(csv_fl);
        if (!csvFileStatic.sync()) sd_note_write_error();   // 失敗したら SD の異常（BUG-119。sync() = flush() の成否を返す版）
        TIMING_END(ts_savecsv_flush, csv_fl);
        last_flush_ms = millis();
      }
    }
    // ★ 書き込みに失敗していたら SD の異常にする（BUG-119）。以前はここで毎回 sdError を下ろしていた
    //   （下ろすのは掴み直しの setup_sd() だけでよい。ここへ来るのは good_sd() が true のときだけ）
    if (csvFileStatic.getWriteError()) sd_note_write_error();
  } else {
    if (!sdError) {
      sdError = true;
    }
    sdInitialized = false; // Mark SD card as not initialized for the next attempt
  }
}

// SD.begin() を 2 回目以降に呼ぶ直前に、旧ボリュームを指したままの静的 FsFile を破棄する。
// カード抜き差しやバス異常の後に close() を呼ぶと旧 FAT セクタへ sync を試みて別カードを壊す恐れが
// あるため、SdFat のムーブ代入（ポインタのクリアのみ・I/O なし）でメモリ上の開状態だけを外す。
static void reset_open_files_before_reinit() {
  logFileStatic    = FsFile();
  csvFileStatic    = FsFile();
  rxcsvFile        = FsFile();
  replayFileStatic = FsFile();
  imulog_on_sd_reinit();
}

// 生 IMU ログのバッファ書き出しタスクを生成する。
// bufidx は imulog_take_pending() が返した索引をそのまま渡すこと
//（この索引は Core1 へ引き渡し済みとしてマークされているため、必ず enqueue する必要がある）。
Task createFlushImuLogTask(int bufidx, const char* filename,
                           int year, int month, int day, int hour, int minute, int second) {
  Task t;
  t.type = TASK_FLUSH_IMULOG;
  t.imuLogArgs.bufidx = bufidx;
  t.imuLogArgs.year   = year;
  t.imuLogArgs.month  = month;
  t.imuLogArgs.day    = day;
  t.imuLogArgs.hour   = hour;
  t.imuLogArgs.minute = minute;
  t.imuLogArgs.second = second;
  strncpy(t.imuLogArgs.filename, filename, sizeof(t.imuLogArgs.filename) - 1);
  t.imuLogArgs.filename[sizeof(t.imuLogArgs.filename) - 1] = '\0';
  return t;
}

// 過放電（3.0V 未満）ラッチの本体フラッシュ書き込みタスクを生成する（Core1 専用処理）。
Task createLatchBattTask() {
  Task t;
  t.type = TASK_LATCH_BATT_OVERDISCHARGE;
  return t;
}

// 過放電ラッチの解除タスク（Re:PONS の PONS:BATT_UNLOCK。2026-12-01〜）。中身は unlock_batt_via_serial_core1()。
Task createUnlockBattTask() {
  Task t;
  t.type = TASK_UNLOCK_BATT_OVERDISCHARGE;
  return t;
}

// Re:PONS から過放電ラッチを解除する（Core1）。SD の batt_unlock.txt と同じ後始末（警報を止めてログに残す）。
// ★ パスワードの照合は Core0（ロック画面の中）で済んでいる。ここは解除するだけ。
void unlock_batt_via_serial_core1() {
  uint16_t ev = 0, rst = 0, mv = 0;
  const bool cleared = power_latch_unlock_core1(&ev, &rst, &mv);
  stop_overdischarge_alert_core1();
  if (cleared) {
    log_sdf("BATT OVERDISCHARGE LATCH CLEARED via Re:PONS (events=%u resets=%u last=%.2fV)",
            (unsigned)ev, (unsigned)rst, mv / 1000.0f);
  } else {
    log_sd("BATT LATCH UNLOCK via Re:PONS (already clear)");
  }
}

// ===== 過放電のあとの一番低い電圧（SD の BATT_MIN_FILE。2026-12-01〜。settings.h・power.cpp の batt_min_tick）=====
// 形式: "PONSBMIN1,<本体の固有 ID>,<event_count>,<ラッチの mV>,<一番低い mV>,<CRC16>"
// ★ 本体の固有 ID と event_count で「この本体のいまのラッチの記録か」を確かめる（別の本体のカード・前のラッチの記録は使わない）。
Task createSaveBattMinTask(uint16_t events, uint16_t latch_mv, uint16_t min_mv) {
  Task t;
  t.type = TASK_SAVE_BATT_MIN;
  t.battMinArgs.events   = events;
  t.battMinArgs.latch_mv = latch_mv;
  t.battMinArgs.min_mv   = min_mv;
  return t;
}

void batt_min_save_sd(uint16_t events, uint16_t latch_mv, uint16_t min_mv) {
  ASSERT_SD_CORE1("batt_min_save_sd");
  if (!good_sd()) return;   // 電池だけで動いている間に呼ばれる（PC 接続は USB が要るので来ない）
  char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
  pico_get_unique_board_id_string(id, sizeof(id));
  char body[80], line[96];
  snprintf(body, sizeof(body), "PONSBMIN1,%s,%u,%u,%u", id, (unsigned)events, (unsigned)latch_mv, (unsigned)min_mv);
  snprintf(line, sizeof(line), "%s,%04X", body, (unsigned)link_crc16((const uint8_t*)body, (uint16_t)strlen(body)));
  FsFile f;
  if (!f.open(BATT_MIN_FILE, O_WRONLY | O_CREAT | O_TRUNC)) return;
  f.println(line);
  f.close();
}

void batt_min_load_sd() {
  ASSERT_SD_CORE1("batt_min_load_sd");
  bool ok = false;
  unsigned long events = 0, latch_mv = 0, min_mv = 0;
  FsFile f;
  if (good_sd() && f.open(BATT_MIN_FILE, O_RDONLY)) {
    char line[96] = {0};
    const int n = f.fgets(line, sizeof(line));
    f.close();
    char* comma = (n > 0) ? strrchr(line, ',') : nullptr;
    if (comma) {
      *comma = '\0';
      const unsigned crc = (unsigned)strtoul(comma + 1, nullptr, 16);
      char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
      pico_get_unique_board_id_string(id, sizeof(id));
      char fid[40] = {0};
      if (crc == link_crc16((const uint8_t*)line, (uint16_t)strlen(line)) &&
          sscanf(line, "PONSBMIN1,%39[^,],%lu,%lu,%lu", fid, &events, &latch_mv, &min_mv) == 4 &&
          strcmp(fid, id) == 0 && events > 0 && events <= 0xFFFF && min_mv > 0 && min_mv <= 0xFFFF)
        ok = true;
    }
  }
  power_batt_min_set_loaded_core1(ok, (uint16_t)events, (uint16_t)min_mv);
}

// ===== Web Serial 通信連携タスク生成 =====

// ===== GNSS のバックアップ電池の推定の記録（SD の RTC_BACKUP_FILE）=====
// 1 行だけのテキスト: "PONSRTC1,<本体の固有 ID>,<UTC 秒>,<あと何時間 ×100>,<CRC16>"
//   例: PONSRTC1,E6614103E7452D2F,1794201600,1834,3A7C
// ★ 本体の固有 ID を入れるのは、SD を別の機体へ差し替えたときにその機体の値を読まないため。
// ★ CRC は書いている途中で電源が切れた（O_TRUNC のあと空・途中まで）ときに読まないため。
//   読めなければ rtc_backup.cpp は「記録なし」として安全側から始める。
Task createSaveRtcBackupTask(float hours, float aon_h, uint32_t utc, uint32_t fix_utc) {
  Task t;
  t.type = TASK_SAVE_RTCBK;
  t.rtcBkArgs.hours   = hours;
  t.rtcBkArgs.aon_h   = aon_h;
  t.rtcBkArgs.utc     = utc;
  t.rtcBkArgs.fix_utc = fix_utc;
  return t;
}

// 形式（2026-11-16〜 PONSRTC3）:
//   "PONSRTC3,<本体の固有 ID>,<UTC 秒>,<BT1 の残り ×100 [h]>,<主電池で保てる時間 ×10 [h]>,<最後に測位した UTC 秒>,<CRC16>"
// ★ 4 つめは v7.2 の回路（settings.h の PONS_MAINBOARD_REV）で、いま切っても主電池が BT1 を保てる見込み。v7.1 は 0。
// ★ 5 つめは「入れ直したら速く測位できる期間」（RTC_BACKUP_FAST_H）の起点。0 = 分からない。
//   古い形式（PONSRTC1 は 4・5 つめが無い。PONSRTC2 は 5 つめが無い）も読む（無いものは 0）。
static void rtc_backup_body(char* buf, size_t n, float hours, float aon_h, uint32_t utc, uint32_t fix_utc) {
  char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
  pico_get_unique_board_id_string(id, sizeof(id));
  snprintf(buf, n, "PONSRTC3,%s,%lu,%ld,%ld,%lu", id, (unsigned long)utc, lroundf(hours * 100.0f),
           lroundf((aon_h > 0.0f ? aon_h : 0.0f) * 10.0f), (unsigned long)fix_utc);
}

void rtc_backup_save_sd(float hours, float aon_h, uint32_t utc, uint32_t fix_utc) {
  ASSERT_SD_CORE1("rtc_backup_save_sd");
  // PC 接続中は SD を読み出し専用に保つ。★ 呼ぶ側（rtc_backup_tick()）は PC 接続中はキューに入れずに待つので、
  // ここで戻るのはキューに入れてから接続された回だけ（その回は次の RTC_BACKUP_SAVE_MS まで書かれない）。
  if (webserial_connected) return;
  if (!good_sd()) return;
  char body[80], line[96];
  rtc_backup_body(body, sizeof(body), hours, aon_h, utc, fix_utc);
  snprintf(line, sizeof(line), "%s,%04X", body,
           (unsigned)link_crc16((const uint8_t*)body, (uint16_t)strlen(body)));
  FsFile f;
  if (!f.open(RTC_BACKUP_FILE, O_WRONLY | O_CREAT | O_TRUNC)) return;
  f.println(line);
  f.close();
}

void rtc_backup_load_sd() {
  ASSERT_SD_CORE1("rtc_backup_load_sd");
  bool ok = false; float hours = 0.0f, aon_h = 0.0f; unsigned long utc = 0, fix_utc = 0;
  FsFile f;
  if (good_sd() && f.open(RTC_BACKUP_FILE, O_RDONLY)) {
    char line[96] = {0};
    const int n = f.fgets(line, sizeof(line));
    f.close();
    char* comma = (n > 0) ? strrchr(line, ',') : nullptr;
    if (comma) {
      *comma = '\0';
      const unsigned crc = (unsigned)strtoul(comma + 1, nullptr, 16);
      char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
      pico_get_unique_board_id_string(id, sizeof(id));
      char fid[40] = {0}; long h100 = 0, aon10 = 0;
      const bool crc_ok = (crc == link_crc16((const uint8_t*)line, (uint16_t)strlen(line)));
      const bool parsed =
          (sscanf(line, "PONSRTC3,%39[^,],%lu,%ld,%ld,%lu", fid, &utc, &h100, &aon10, &fix_utc) == 5) ||
          (fix_utc = 0, sscanf(line, "PONSRTC2,%39[^,],%lu,%ld,%ld", fid, &utc, &h100, &aon10) == 4) ||
          (aon10 = 0, sscanf(line, "PONSRTC1,%39[^,],%lu,%ld", fid, &utc, &h100) == 3);
      if (crc_ok && parsed && strcmp(fid, id) == 0 && h100 >= 0 && aon10 >= 0) {
        ok = true;
        hours = h100 / 100.0f;
        aon_h = aon10 / 10.0f;
      }
    }
  }
  rtc_backup_set_loaded_core1(ok, hours, aon_h, (uint32_t)utc, ok ? (uint32_t)fix_utc : 0);
  log_sdf("RTC BACKUP record: %s", ok ? "loaded" : "none (no file / other unit / broken)");
}

// ===== 静止で確かめたジャイロのゼロ点（SD の GYRO_BIAS_FILE。2026-11-18〜）=====
// 1 行だけのテキスト: "PONSGB1,<本体の固有 ID>,<x>,<y>,<z>,<CRC16>"（x/y/z はセンサー軸のゼロ点 ×10000 [deg/s]）
//   例: PONSGB1,E6614103E7452D2F,-12,35,432,3A7C
// ★ 本体の固有 ID は rtc_backup.txt と同じ理由（SD を別の機体へ差し替えたときにその機体の値を読まない）。
//   SCH16T を同じ本体で付け替えたときは前の値を読んでしまうが、食い違えば続けて 2 つの窓で確かめ直すだけ（attitude.cpp）。
// ★ CRC は書いている途中で電源が切れたときに読まないため。読めなければ「記録なし」（続けて 2 つの窓で確かめる）。
static volatile bool s_gb_ready = false;   // Core1 が読めた記録を置いた（Core0 が受けたら false）
static float s_gb[3]    = {0, 0, 0};

Task createSaveGyroBiasTask(const float b[3]) {
  Task t;
  t.type = TASK_SAVE_GYROBIAS;
  for (int i = 0; i < 3; i++) t.gyroBiasArgs.b[i] = b[i];
  return t;
}

void gyro_bias_save_sd(const float b[3]) {
  ASSERT_SD_CORE1("gyro_bias_save_sd");
  if (webserial_connected) return;   // PC 接続中は SD を読み出し専用に保つ（呼ぶ側も接続中は待つ）
  if (!good_sd()) return;
  char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
  pico_get_unique_board_id_string(id, sizeof(id));
  char body[80], line[96];
  snprintf(body, sizeof(body), "PONSGB1,%s,%ld,%ld,%ld", id,
           lroundf(b[0] * 57.29578f * 10000.0f), lroundf(b[1] * 57.29578f * 10000.0f), lroundf(b[2] * 57.29578f * 10000.0f));
  snprintf(line, sizeof(line), "%s,%04X", body, (unsigned)link_crc16((const uint8_t*)body, (uint16_t)strlen(body)));
  FsFile f;
  if (!f.open(GYRO_BIAS_FILE, O_WRONLY | O_CREAT | O_TRUNC)) return;
  f.println(line);
  f.close();
}

void gyro_bias_load_sd() {
  ASSERT_SD_CORE1("gyro_bias_load_sd");
  bool ok = false; long v[3] = {0, 0, 0};
  FsFile f;
  if (good_sd() && f.open(GYRO_BIAS_FILE, O_RDONLY)) {
    char line[96] = {0};
    const int n = f.fgets(line, sizeof(line));
    f.close();
    char* comma = (n > 0) ? strrchr(line, ',') : nullptr;
    if (comma) {
      *comma = '\0';
      const unsigned crc = (unsigned)strtoul(comma + 1, nullptr, 16);
      char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
      pico_get_unique_board_id_string(id, sizeof(id));
      char fid[40] = {0};
      const long lim = lroundf(ESKF_BIAS_LEARN_MAX_RADS * 57.29578f * 10000.0f);
      if (crc == link_crc16((const uint8_t*)line, (uint16_t)strlen(line)) &&
          sscanf(line, "PONSGB1,%39[^,],%ld,%ld,%ld", fid, &v[0], &v[1], &v[2]) == 4 && strcmp(fid, id) == 0 &&
          labs(v[0]) <= lim && labs(v[1]) <= lim && labs(v[2]) <= lim) {
        ok = true;
      }
    }
  }
  if (ok) {
    mutex_enter_blocking(&taskQueueMutex);
    for (int i = 0; i < 3; i++) s_gb[i] = (float)v[i] / 10000.0f / 57.29578f;
    s_gb_ready = true;
    mutex_exit(&taskQueueMutex);
    log_sdf("GYRO BIAS record: loaded x=%+.4f y=%+.4f z=%+.4f deg/s", v[0] / 10000.0f, v[1] / 10000.0f, v[2] / 10000.0f);
  } else {
    log_sdf("GYRO BIAS record: none (no file / other unit / broken)");
  }
}

bool gyro_bias_take_loaded(float b[3]) {
  if (!s_gb_ready) return false;   // 毎ループ呼ばれるので、無いときはロックを取らない
  bool got = false;
  mutex_enter_blocking(&taskQueueMutex);
  if (s_gb_ready) {
    for (int i = 0; i < 3; i++) b[i] = s_gb[i];
    s_gb_ready = false;
    got = true;
  }
  mutex_exit(&taskQueueMutex);
  return got;
}

// ===== GNSS の航法データベース（SD の GNSS_DBD_FILE。gnss_dbd.cpp）=====
// 中身: 64 バイトの頭（GnssDbdHead）＋ UBX-MGA-DBD のフレームを受けた順に並べたもの。
// ★ 書くときは一時ファイル（GNSS_DBD_TMP_FILE）に書き切ってから名前を替える。書いている途中で電源が切れても
//   前の版が残る。古い版を消してから名前を替えるまでの間に切れたら、読むときに一時ファイルのほうを使う
//   （CRC で確かめるので、書きかけの一時ファイルは使われない）。
// ★ 本体の固有 ID を入れて、別の機体の SD なら読まない（DBD は作った受信機へだけ戻す前提）。
//   GNSS チップの固有 ID の照合は Core0（gnss_dbd.cpp。GNSS から聞くため）。
Task createSaveDbdTask() {
  Task t;
  t.type = TASK_SAVE_DBD;
  return t;
}
Task createLoadDbdTask() {
  Task t;
  t.type = TASK_LOAD_DBD;
  return t;
}

#if GNSS_DBD_ENABLE
static const char* dbd_read_file(const char* path, GnssDbdHead* h) {
  if (!good_sd()) return "no SD";
  FsFile f;
  if (!f.open(path, O_RDONLY)) return "no file";
  uint8_t* buf = gnss_dbd_buffer_core1();
  char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
  pico_get_unique_board_id_string(id, sizeof(id));
  const char* why = nullptr;
  if (f.read(h, sizeof(*h)) != (int)sizeof(*h)) {
    why = "short header";
  } else {
    h->board_id[sizeof(h->board_id) - 1] = '\0';
    if (memcmp(h->magic, GNSS_DBD_MAGIC, 8) != 0)                                     why = "not a DBD file";
    else if (h->head_crc != link_crc16((const uint8_t*)h, offsetof(GnssDbdHead, head_crc))) why = "header CRC";
    else if (strcmp(h->board_id, id) != 0)                                            why = "other unit";
    else if (h->bytes == 0 || h->bytes > GNSS_DBD_BUF_BYTES || h->count == 0)        why = "bad size";
  }
  if (!why) {
    for (uint32_t off = 0; off < h->bytes && !why; ) {
      const uint32_t n = (h->bytes - off > 2048) ? 2048 : (h->bytes - off);
      if (f.read(buf + off, n) != (int)n) why = "short data";
      off += n;
      // 意図して直さない（2026-11-14 の監査）: 長い SD の処理の中では loop_tone() は回さない（トーンの間隔が延びるだけ。地上の処理）
      loop_sound();   // 音を途切れさせない
    }
  }
  f.close();
  if (!why && h->data_crc != link_crc16(buf, (uint16_t)h->bytes)) why = "data CRC";
  if (!why && !gnss_dbd_frames_ok(buf, h->bytes, h->count))       why = "bad frames";
  return why;
}
#endif

void gnss_dbd_load_sd() {
  ASSERT_SD_CORE1("gnss_dbd_load_sd");
#if GNSS_DBD_ENABLE
  const uint32_t t0 = millis();
  GnssDbdHead h;
  memset(&h, 0, sizeof(h));
  const char* why = dbd_read_file(GNSS_DBD_FILE, &h);
  if (why && strcmp(why, "no SD") != 0) {   // 名前を替える前に切れていたら一時ファイルが残っている
    GnssDbdHead h2;
    memset(&h2, 0, sizeof(h2));
    if (dbd_read_file(GNSS_DBD_TMP_FILE, &h2) == nullptr) {
      h = h2; why = nullptr;
      // 一時ファイルを本体の名前にしておく。このままだと次の書き込みが一時ファイルを O_TRUNC で空にした瞬間、
      // ちゃんとしたものが SD に 1 つも無くなる（そこで電源が切れたら失う）。PC 接続中は SD に書かない。
      if (!webserial_connected) {
        if (SD.exists(GNSS_DBD_FILE)) SD.remove(GNSS_DBD_FILE);
        SD.rename(GNSS_DBD_TMP_FILE, GNSS_DBD_FILE);
      }
    }
  }
  gnss_dbd_loaded_core1(why == nullptr, &h, why ? why : "");
  const unsigned long ms = (unsigned long)(millis() - t0);   // 起動時の Core1 を止めた時間（音の途切れの手がかり）
  if (why) {
    log_sdf("GNSS DBD file: none (%s, %lums)", why, ms);
  } else {
    const uint32_t days = h.utc / 86400UL, sod = h.utc % 86400UL;
    // 1970-01-01 からの日数 → 年月日（Howard Hinnant の civil_from_days）
    const int32_t z = (int32_t)days + 719468;
    const int32_t era = z / 146097;
    const uint32_t doe = (uint32_t)(z - era * 146097);
    const uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const uint32_t mp = (5 * doy + 2) / 153;
    const unsigned d = doy - (153 * mp + 2) / 5 + 1;
    const unsigned m = mp < 10 ? mp + 3 : mp - 9;
    const int y = (int)yoe + era * 400 + (m <= 2);
    log_sdf("GNSS DBD file: %u msgs %lu bytes, saved %04d-%02u-%02u %02lu:%02luZ (read %lums)",
            h.count, (unsigned long)h.bytes, y, m, d,
            (unsigned long)(sod / 3600), (unsigned long)((sod / 60) % 60), ms);
  }
#else
  gnss_dbd_loaded_core1(false, nullptr, "disabled");
#endif
}

void gnss_dbd_save_sd() {
  ASSERT_SD_CORE1("gnss_dbd_save_sd");
#if GNSS_DBD_ENABLE
  const uint32_t t0 = millis();
  GnssDbdHead h;
  if (!gnss_dbd_head_for_save_core1(&h)) return;   // 頼まれていない
  if (webserial_connected) { gnss_dbd_saved_core1(false, "PC connected", 0); return; }   // PC 接続中は SD を読み出し専用に保つ
  if (!good_sd())          { gnss_dbd_saved_core1(false, "no SD", 0); return; }
  const uint8_t* buf = gnss_dbd_buffer_core1();
  char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
  pico_get_unique_board_id_string(id, sizeof(id));
  strlcpy(h.board_id, id, sizeof(h.board_id));
  h.data_crc = link_crc16(buf, (uint16_t)h.bytes);
  h.head_crc = link_crc16((const uint8_t*)&h, offsetof(GnssDbdHead, head_crc));

  FsFile f;
  if (!f.open(GNSS_DBD_TMP_FILE, O_WRONLY | O_CREAT | O_TRUNC)) { gnss_dbd_saved_core1(false, "open", millis() - t0); return; }
  bool ok = (f.write(&h, sizeof(h)) == sizeof(h));
  for (uint32_t off = 0; ok && off < h.bytes; ) {
    const uint32_t n = (h.bytes - off > 2048) ? 2048 : (h.bytes - off);
    ok = (f.write(buf + off, n) == n);
    off += n;
    loop_sound();   // 音を途切れさせない
  }
  ok = f.close() && ok;
  if (!ok) { SD.remove(GNSS_DBD_TMP_FILE); gnss_dbd_saved_core1(false, "write", millis() - t0); return; }
  if (SD.exists(GNSS_DBD_FILE) && !SD.remove(GNSS_DBD_FILE)) { gnss_dbd_saved_core1(false, "remove old", millis() - t0); return; }
  if (!SD.rename(GNSS_DBD_TMP_FILE, GNSS_DBD_FILE))           { gnss_dbd_saved_core1(false, "rename", millis() - t0); return; }
  gnss_dbd_saved_core1(true, "", millis() - t0);
#endif
}

Task createSerialListTask(bool all) {
  Task t;
  t.type = TASK_SERIAL_LIST;
  t.serialListArgs.all = all;
  return t;
}

Task createSerialGetTask(const char* filename, uint32_t tail, uint32_t jst_start, uint32_t jst_end,
                         uint32_t range_from, uint32_t range_len) {
  Task t;
  t.type = TASK_SERIAL_GET;
  t.serialGetArgs.tail = tail;
  t.serialGetArgs.jst_start = jst_start;
  t.serialGetArgs.jst_end = jst_end;
  t.serialGetArgs.range_from = range_from;
  t.serialGetArgs.range_len = range_len;
  if (filename) {
    strlcpy(t.serialGetArgs.filename, filename, sizeof(t.serialGetArgs.filename));
  } else {
    t.serialGetArgs.filename[0] = '\0';
  }
  return t;
}

Task createSerialSettingsGetTask() {
  Task t;
  t.type = TASK_SERIAL_SETTINGS_GET;
  return t;
}

Task createSerialSettingsSetTask(const char* key, const char* value) {
  Task t;
  t.type = TASK_SERIAL_SETTINGS_SET;
  strlcpy(t.serialSetArgs.key, key ? key : "", sizeof(t.serialSetArgs.key));
  strlcpy(t.serialSetArgs.value, value ? value : "", sizeof(t.serialSetArgs.value));
  return t;
}

Task createSerialSettingsSaveTask(const char* weight_kg) {
  Task t;
  t.type = TASK_SERIAL_SETTINGS_SAVE;
  strlcpy(t.serialSaveSettingsArgs.weight_kg, weight_kg, sizeof(t.serialSaveSettingsArgs.weight_kg));
  return t;
}

Task createSerialWipeScanTask(uint8_t mask) {
  Task t;
  memset(&t.serialWipeArgs, 0, sizeof(t.serialWipeArgs));
  t.type = TASK_SERIAL_WIPE_SCAN;
  t.serialWipeArgs.mask = mask;
  return t;
}

Task createSerialWipeTask(uint8_t mask, uint32_t count, uint32_t fp, uint16_t code, const char* stamp, const char* password) {
  Task t;
  memset(&t.serialWipeArgs, 0, sizeof(t.serialWipeArgs));
  t.type = TASK_SERIAL_WIPE;
  t.serialWipeArgs.mask  = mask;
  t.serialWipeArgs.count = count;
  t.serialWipeArgs.fp    = fp;
  t.serialWipeArgs.code  = code;
  strlcpy(t.serialWipeArgs.stamp, stamp ? stamp : "", sizeof(t.serialWipeArgs.stamp));
  strlcpy(t.serialWipeArgs.password, password ? password : "", sizeof(t.serialWipeArgs.password));
  return t;
}

Task createSerialTrashEmptyTask(uint32_t count, uint32_t fp, uint16_t code, const char* password) {
  Task t;
  memset(&t.serialWipeArgs, 0, sizeof(t.serialWipeArgs));
  t.type = TASK_SERIAL_TRASH_EMPTY;
  t.serialWipeArgs.count = count;
  t.serialWipeArgs.fp    = fp;
  t.serialWipeArgs.code  = code;
  strlcpy(t.serialWipeArgs.password, password ? password : "", sizeof(t.serialWipeArgs.password));
  return t;
}

Task createSerialTrashRestoreTask(const char* batch) {
  Task t;
  memset(&t.serialWipeArgs, 0, sizeof(t.serialWipeArgs));
  t.type = TASK_SERIAL_TRASH_RESTORE;
  strlcpy(t.serialWipeArgs.batch, batch ? batch : "", sizeof(t.serialWipeArgs.batch));
  return t;
}

// オープン中のログファイルを安全に flush/close して SD を静止させる（Core1専用）
static void webserial_prepare_sd() {
  if (csvFileStatic.isOpen()) {
    csvFileStatic.sync();
    csvFileStatic.close();
  }
  if (rxcsvFile.isOpen()) {
    rxcsvFile.sync();
    rxcsvFile.close();
  }
  if (logFileStatic.isOpen()) {
    logFileStatic.sync();
    logFileStatic.close();
  }
  // 生 IMU ログのハンドルも安全に sync してクローズ
  imulog_flush_and_close();
}

// PC へ送っている間に捨てたタスクがあれば log.txt に残す（Core1 専用。送り終えたあと・やめたあとに呼ぶ）
static void xfer_log_dropped() {
  const uint32_t n = s_xfer_dropped;
  if (n == 0) return;
  s_xfer_dropped = 0;
  log_sdf("PC XFER: %lu tasks dropped (queue full while sending; log lines of that time are lost)", (unsigned long)n);
}

// 標準 CRC32 (IEEE 802.3, poly 0xEDB88320)
// ★ 表を引く（2026-11-15〜）。それまでは 1 バイトごとに 8 回まわしていて、数十 MB の生 IMU ログを送るときに効いていた。
//   表（1KB）は最初に使うときに作る。呼ぶのは Core1 だけ（serial_send_csv_file）。
static uint32_t calc_crc32_step(uint32_t crc, const uint8_t* data, size_t len) {
  static uint32_t table[256];
  static bool table_ready = false;
  if (!table_ready) {
    for (uint32_t i = 0; i < 256; i++) {
      uint32_t c = i;
      for (int j = 0; j < 8; j++) c = (c >> 1) ^ (0xEDB88320 & -(c & 1));
      table[i] = c;
    }
    table_ready = true;
  }
  while (len--) {
    crc = (crc >> 8) ^ table[(crc ^ *data++) & 0xFF];
  }
  return crc;
}

// 一覧の 1 行 "PONS:FILE,<パス>,<バイト数>,<更新日時>" を出す（Core1専用）
static void print_file_entry(const char* path, uint32_t fsize, uint16_t pdate, uint16_t ptime) {
  Serial.printf("PONS:FILE,%s,%lu,%04d-%02d-%02d %02d:%02d:%02d\r\n",
                path, (unsigned long)fsize, FS_YEAR(pdate), FS_MONTH(pdate), FS_DAY(pdate),
                FS_HOUR(ptime), FS_MINUTE(ptime), FS_SECOND(ptime));
}

// 指定ディレクトリ内のファイルを列挙してシリアル出力する（Core1専用）
// csv_only: .csv だけ出す（ふつうの一覧）。false なら全部のファイル（PONS:LIST,ALL。開発用）。
// subdirs:  中のフォルダも 1 段だけ入って出す（ルートから呼ぶときだけ true。それより深くは入らない）。
static void list_files_in_dir(const char* dirpath, const char* prefix, bool csv_only, bool subdirs) {
  FsFile dir = SD.open(dirpath);
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return;
  }

  while (true) {
    if (webserial_cancel_requested || !webserial_connected || !usb_power_present()) break;

    FsFile entry = dir.openNextFile();
    if (!entry) break;

    char name[64];
    entry.getName(name, sizeof(name));
    bool isdir = entry.isDirectory();
    bool hidden = entry.isHidden();   // Windows の System Volume Information など
    uint32_t fsize = isdir ? 0 : entry.size();
    uint16_t pdate = 0, ptime = 0;
    if (!isdir) {
      entry.getModifyDateTime(&pdate, &ptime);
    }
    entry.close();

    // 隠しファイル除外（Mac の ._xxx・.Spotlight-V100 など）
    if (hidden || name[0] == '.' || (name[0] == '/' && name[1] == '.')) continue;

    if (isdir) {
      // ルートの直下のフォルダだけ入る（data / received / imuraw と、人が置いたフォルダ）
      if (subdirs) list_files_in_dir(name, name, csv_only, false);
      continue;
    }

    if (csv_only) {
      // .csv または .CSV か判定
      size_t len = strlen(name);
      if (len < 4) continue;
      if (strcasecmp(name + len - 4, ".csv") != 0) continue;
    }

    char fullpath[96];
    if (prefix && prefix[0] != '\0') {
      snprintf(fullpath, sizeof(fullpath), "%s/%s", prefix, name);
    } else {
      strlcpy(fullpath, name, sizeof(fullpath));
    }
    print_file_entry(fullpath, fsize, pdate, ptime);

    loop_sound();
    yield();
  }
  dir.close();
}

static void serial_print_sdinfo();   // SD の空き容量の行（下の「SD の整理」の節）

// SD 内のファイルを列挙してシリアル出力（Core1専用）
// all = false（PONS:LIST）: 飛行 CSV（data/ と received/）と log.txt だけ。
// all = true （PONS:LIST,ALL。2026-11-15〜）: ルートと、その直下のフォルダの全部のファイル（生 IMU ログ imuraw/*.bin・
//   settings.txt・gnss_dbd.bin など）。Re:PONS の開発用のタブが使う。送るほう（PONS:GET）はもとからどのパスでも
//   中身をそのまま送るので、バイナリもそのまま取れる。★ PONS:GET の受けるパスは 63 バイトまで（それより長い名前は一覧に出ても取れない）。
void serial_list_csv_files(bool all) {
  ASSERT_SD_CORE1("serial_list_csv_files");
  if (!good_sd()) {
    Serial.println("PONS:ERROR,SD_NOT_READY");
    return;
  }
  webserial_prepare_sd();
  // ★ 中断の印はここで下ろさない（2026-11-14、BUG-92）。Core0 が一覧を積む前に下ろしてある（PONS:GET と同じ）。
  //   ここで下ろすと、待っている間に来た CANCEL や再接続（CONNECT）が消えて一覧を最後まで流していた。

  if (all) {
    // ルートから 1 段ぶん全部（log.txt もこの中で出る）
    list_files_in_dir("/", "", false, true);
    serial_print_sdinfo();   // SD の空き容量（2026-11-25〜。知らない Re:PONS は読み捨てる）
    Serial.println("PONS:LIST_END");
    return;
  }

  list_files_in_dir(REPLAY_FLIGHT_DIR, REPLAY_FLIGHT_DIR, true, false);
  list_files_in_dir(REPLAY_RECEIVED_DIR, REPLAY_RECEIVED_DIR, true, false);

  // ルートの log.txt も出す（2026-11-11〜。Re:PONS が種別「ログ」で開き、起動ごとに分けてグラフにする）。
  // ★ 消されずに伸び続ける（数 MB になる）ので、ビューアはふつう末尾だけを PONS:GETTAIL で取る。
  //   開いている書き込みのハンドルは上の webserial_prepare_sd() が閉じてある。
  // ゴミ箱から戻した古い log.txt（log_r003.txt。src/sd_wipe_rules.h）も出す（2026-11-25〜）。Mac の ._ は出さない
  if (!(webserial_cancel_requested || !webserial_connected || !usb_power_present())) {
    FsFile root = SD.open("/", O_RDONLY);
    if (root && root.isDirectory()) {
      while (true) {
        FsFile e = root.openNextFile();
        if (!e) break;
        char name[64];
        const bool named = e.getName(name, sizeof(name)) > 0;
        if (named && !e.isDirectory() && name[0] != '.' &&
            sdwipe_category(SDWIPE_DIR_ROOT, name) == SDWIPE_CAT_LOGTXT) {
          uint16_t pdate = 0, ptime = 0;
          e.getModifyDateTime(&pdate, &ptime);
          print_file_entry(name, e.size(), pdate, ptime);
        }
        e.close();
      }
    }
    if (root) root.close();
  }

  serial_print_sdinfo();   // SD の空き容量（2026-11-25〜。知らない Re:PONS は読み捨てる）
  // 意図して直さない（2026-11-14 の監査）: 中断・切断のあとも LIST_END は出す（ビューアが「走査中」から抜ける印で、害が無い）
  Serial.println("PONS:LIST_END");
}

// 指定されたファイルをストリーミング送出（Core1専用）。中身はそのまま送る（CSV でもバイナリでも同じ）
// tail が 0 でなく、ファイルがそれより大きければ、末尾の tail バイトだけ送る（PONS:GETTAIL。伸び続ける log.txt 用）。
// jst_end > jst_start のときは生 IMU ログ（28B/rec）を粗スキャンして該当 JST 秒範囲だけ送る（PONS:GETIMU）。
// range_len > 0 のときは range_from から range_len バイト（ファイルの終わりで切る）だけ送る（PONS:GETRANGE。2026-11-25〜）。
//   大きいファイルを PC が 1MB ずつ取り、CRC が合わない塊だけ取り直すため。USB の転送の途中でバイトが抜けることがあり
//   （2026-11-25 の調査。生 IMU ログ 4 本とも 0.002〜0.04%。SD のファイルは無事）、全部を 1 回で送ると 1 か所の抜けで全部やり直しになる。
void serial_send_csv_file(const char* filename, uint32_t tail, uint32_t jst_start, uint32_t jst_end,
                          uint32_t range_from, uint32_t range_len) {
  ASSERT_SD_CORE1("serial_send_csv_file");
  if (!good_sd()) {
    Serial.println("PONS:ERROR,SD_NOT_READY");
    return;
  }
  if (!filename || filename[0] == '\0') {
    Serial.println("PONS:ERROR,INVALID_FILENAME");
    return;
  }
  // ★ 待っている間に PONS:CANCEL・切断が来ていたら始めない（2026-11-13、BUG-76）。フラグは Core0 が GET を入れる前に下ろす。
  //   以前は DATA_START を出したあとでフラグを下ろしていたので、待っている間の CANCEL を消して全部送っていた。
  if (webserial_cancel_requested || !webserial_connected || !usb_power_present()) {
    if (usb_power_present()) Serial.println("PONS:CANCEL_OK");
    return;
  }
  webserial_prepare_sd();

  FsFile file = SD.open(filename, O_RDONLY);
  if (!file || file.isDirectory()) {
    if (file) file.close();
    Serial.println("PONS:ERROR,FILE_NOT_FOUND");
    return;
  }

  // ★ 8KB ずつ読む（2026-11-15〜。Core1 専用 static バッファ）
  static uint8_t buf[8192];

  const uint32_t file_size = file.size();
  uint32_t from = 0;
  uint32_t end_pos = file_size;
  const bool ranged = (range_len > 0);

  if (ranged) {
    // PONS:GETRANGE — 位置と長さをそのまま使う（行の頭にも合わせない。バイナリをバイト単位で継ぎ合わせるため）
    if (range_from > file_size) {
      file.close();
      Serial.println("PONS:ERROR,INVALID_RANGE");
      return;
    }
    from = range_from;
    end_pos = (range_len < file_size - from) ? (from + range_len) : file_size;
    if (from > 0) file.seekSet(from);
  } else if (jst_end > jst_start) {
    // PONS:GETIMU — 28B 固定長レコードを 224KB（約 16 秒）刻みで粗スキャンし、
    // GNSSVEL (id=0x10) の iTOW から JST 日内秒が [jst_start, jst_end] に入る範囲を特定する。
    constexpr uint32_t REC_SIZE = 28UL;
    constexpr uint8_t  ID_GNSSVEL = 0x10;
    const uint32_t aligned_size = (file_size / REC_SIZE) * REC_SIZE;
    const uint32_t step = REC_SIZE * 8000UL;   // 224,000 B (約 16 秒分)
    constexpr size_t PROBE_CHUNK = REC_SIZE * 73UL; // 2,044 B (約 0.15 秒分ずつ読んで見つかり次第終了)
    uint32_t first_hit = 0xFFFFFFFFUL;
    uint32_t last_hit = 0;
    bool found = false;
    uint32_t iter = 0;

    for (uint32_t pos = 0; pos < aligned_size; pos += step) {
      if (webserial_cancel_requested || !webserial_connected || !usb_power_present()) {
        file.close();
        if (usb_power_present()) Serial.println("PONS:CANCEL_OK");
        return;
      }
      file.seekSet(pos);
      bool got_time = false;
      uint32_t jst_s = 0;
      // 最大 8 回 (約 16KB ≒ 1.2 秒分) 読んで GNSSVEL (1〜4Hz) を 1 件拾ったら即抜ける
      for (int c = 0; c < 8 && !got_time; c++) {
        int n = file.read(buf, PROBE_CHUNK);
        if (n < (int)REC_SIZE) break;
        for (int off = 0; off + (int)REC_SIZE <= n; off += (int)REC_SIZE) {
          if (buf[off + 8] == ID_GNSSVEL) {
            uint32_t itow_ms = (uint32_t)buf[off + 4] |
                               ((uint32_t)buf[off + 5] << 8) |
                               ((uint32_t)buf[off + 6] << 16) |
                               ((uint32_t)buf[off + 7] << 24);
            // GPS 時系 -> UTC (閏秒 18s) -> JST (+9h = +32400s) => +32382s
            jst_s = ((itow_ms / 1000UL) + 32382UL) % 86400UL;
            got_time = true;
            break;
          }
        }
        if (n < (int)PROBE_CHUNK) break;
      }
      if (got_time && jst_s >= jst_start && jst_s <= jst_end) {
        if (!found) first_hit = pos;
        last_hit = pos;
        found = true;
      }
      if ((++iter & 7) == 0) {
        loop_sound();
        yield();
      }
    }
    if (!found) {
      file.close();
      Serial.println("PONS:ERROR,IMU_RANGE_NOT_FOUND");
      return;
    }
    from = (first_hit > step) ? (first_hit - step) : 0;
    end_pos = (last_hit + step * 2UL < aligned_size) ? (last_hit + step * 2UL) : aligned_size;
    file.seekSet(from);
  } else if (tail > 0 && tail < file_size) {
    from = file_size - tail;
    file.seekSet(from);
    // 行の頭まで進める（1KB 以内に改行が無ければ、そこから送る）
    uint8_t c;
    for (uint32_t k = 0; k < 1024 && file.read(&c, 1) == 1; k++) {
      if (c == '\n') { from = file.curPosition(); break; }
    }
    file.seekSet(from);
  }

  uint32_t total_size = end_pos - from;
  // GETRANGE は 0 から始まる塊でも位置を付け、4 つめにファイル全体の大きさを付ける（PC は一覧のあとに伸びた・縮んだを知る）
  if (ranged)        Serial.printf("PONS:DATA_START,%s,%lu,%lu,%lu\r\n", filename, (unsigned long)total_size,
                                   (unsigned long)from, (unsigned long)file_size);
  else if (from > 0) Serial.printf("PONS:DATA_START,%s,%lu,%lu\r\n", filename, (unsigned long)total_size, (unsigned long)from);
  else               Serial.printf("PONS:DATA_START,%s,%lu\r\n", filename, (unsigned long)total_size);

  uint32_t crc = 0xFFFFFFFF;
  // 行の頭に合わせたあと（GETTAIL / GETIMU）は、まず次のセクタの境目まで読む（そのあとの読み出しをセクタ単位にそろえる）
  size_t want = sizeof(buf) - (size_t)(from % 512);

  // 全バイトを書き切る（Core1 専用）。
  // ★ arduino-pico の SerialUSB::write() は tud_cdc_write_available()==0 が 1 秒続くと途中で break して
  //   written < len を返す。戻り値を捨てるとそのチャンクの残りが欠落し、サイズ不足＋CRC 不一致になる。
  //   512B 単位で書き切って全バイト送出を保証しつつ、Core0 との USB ミューテックス待ちやキャンセル応答も軽く保つ。
  //   10 秒連続で 1 バイトも書けなければ TX_TIMEOUT で中断する（欠落したまま DATA_END を出さない）。
  auto write_all_or_abort = [&](const uint8_t* data, size_t len) -> bool {
    size_t off = 0;
    bool stalling = false;
    uint32_t stall_start_ms = 0;
    while (off < len) {
      if (webserial_cancel_requested || !webserial_connected || !usb_power_present()) {
        if (file.isOpen()) file.close();
        // ★ 切断（PONS:DISCONNECT・ボタン）でやめたときも終わりの印を出す（BUG-76）。PC は行の頭の印で転送の終わりを知るので、
        //   出さないと受信待ちのまま残る。PONS:BYE は Core0 がこのあとに出す（webserial_say_bye）。
        if (usb_power_present()) {
          Serial.println("\r\nPONS:CANCEL_OK");
        }
        xfer_log_dropped();
        return false;
      }
      const size_t chunk = (len - off > 512) ? 512 : (len - off);
      const size_t w = Serial.write(data + off, chunk);
      if (w > 0) {
        off += w;
        stalling = false;
      } else {
        const uint32_t now = millis();
        if (!stalling) {
          stalling = true;
          stall_start_ms = now;
        } else if ((uint32_t)(now - stall_start_ms) >= 10000UL) {
          if (file.isOpen()) file.close();
          if (usb_power_present()) {
            Serial.println("\r\nPONS:ERROR,TX_TIMEOUT");
          }
          log_sdf("PC XFER: TX timeout (%s)", filename);
          xfer_log_dropped();
          return false;
        }
        loop_sound();
        delay(1);
      }
    }
    return true;
  };

  uint32_t remaining = total_size;
  while (remaining > 0 && file.available()) {
    // 中断要求または USB ケーブル抜去・切断検知時は即座にファイルを閉じて抜ける
    if (webserial_cancel_requested || !webserial_connected || !usb_power_present()) {
      file.close();
      if (usb_power_present()) {
        Serial.println("\r\nPONS:CANCEL_OK");
      }
      xfer_log_dropped();
      return;
    }
    size_t to_read = (remaining < want) ? (size_t)remaining : want;
    int n = file.read(buf, to_read);
    want = sizeof(buf);
    if (n <= 0) break;
    remaining -= (uint32_t)n;

    crc = calc_crc32_step(crc, buf, (size_t)n);
    if (!write_all_or_abort(buf, (size_t)n)) return;

    loop_sound();
    yield();
  }

  file.close();
  crc ^= 0xFFFFFFFF;
  char endline[32];
  const int elen = snprintf(endline, sizeof(endline), "\r\nPONS:DATA_END,%08lX\r\n", (unsigned long)crc);
  if (elen > 0 && !write_all_or_abort((const uint8_t*)endline, (size_t)elen)) return;
  Serial.flush();
  xfer_log_dropped();
}

// ============================================================
// Web Serial: 本体設定の取得・変更・保存（Core1 専用）
//   ・PONS:SETTINGS_GET  → 全設定の現在値と settings.txt への記載有無、目的地一覧を返す
//   ・PONS:SETTINGS_SET  → 1 項目を setter に通して反映し、変更を log.txt に残す
//   ・PONS:SETTINGS_SAVE → 整合チェック後に saveSettings() で settings.txt へ原子的に保存
// ============================================================
void serial_send_settings() {
  ASSERT_SD_CORE1("serial_send_settings");
  uint64_t in_file_mask = 0;

  if (good_sd()) {
    webserial_prepare_sd();
    FsFile file = SD.open(SETTINGS_FILE, FILE_READ);
    if (file) {
      char line[MAX_LINE_LENGTH];
      int linePos = 0;
      auto mark_line = [&](char* buf) {
        char* colon = strchr(buf, ':');
        if (!colon) return;
        *colon = '\0';
        for (int i = 0; i < numSettings && i < 64; i++) {
          if (strcmp(settings[i].id, buf) == 0) {
            in_file_mask |= (1ULL << i);
            break;
          }
        }
      };
      while (file.available()) {
        char c = (char)file.read();
        if (c == '\n' || c == '\r' || linePos >= MAX_LINE_LENGTH - 1) {
          line[linePos] = '\0';
          linePos = 0;
          if (line[0] != '\0') mark_line(line);
        } else {
          line[linePos++] = c;
        }
      }
      if (linePos > 0) {
        line[linePos] = '\0';
        mark_line(line);
      }
      file.close();
    }
  }

  char val[MAX_SETTING_LENGTH];
  for (int i = 0; i < numSettings; i++) {
    val[0] = '\0';
    settings[i].getter(val, sizeof(val));
    const int in_file = (i < 64 && (in_file_mask & (1ULL << i))) ? 1 : 0;
    Serial.printf("PONS:SETTING,%s,%s,%d\r\n", settings[i].id, val, in_file);
  }
  if (good_sd()) serial_send_pilon_settings();   // パイロン座標（pilon.<NAME>。2026-11-23〜）
  serial_send_destcsv();                          // 内蔵の目的地と destinations.csv の中身
  for (int i = 0; i < destinations_count; i++) {
    Serial.printf("PONS:DEST,%s\r\n", extradestinations[i].name);
  }
  Serial.println("PONS:SETTINGS_END");
  Serial.flush();
}

void serial_apply_setting(const char* key, const char* value) {
  ASSERT_SD_CORE1("serial_apply_setting");
  if (!key || key[0] == '\0') {
    Serial.println("PONS:SETTINGS_ERR,UNKNOWN_KEY,");
    return;
  }
  if (strncmp(key, "pilon.", 6) == 0) {   // パイロン座標（2026-11-23〜。保存は SAVE、反映は次の起動）
    serial_apply_pilon_setting(key, value);
    return;
  }
  if (strncmp(key, "destcsv.", 8) == 0) { // destinations.csv の中身（書くのは SAVE、反映は次の起動）
    serial_apply_destcsv(key, value);
    return;
  }
  if (strcmp(key, AIRSPEED_WEIGHT_KEY) == 0) {
    Serial.println("PONS:SETTINGS_ERR,USE_SETTINGS_SAVE,airspeed_weight_kg");
    return;
  }
  int idx = -1;
  for (int i = 0; i < numSettings; i++) {
    if (strcmp(settings[i].id, key) == 0) {
      idx = i;
      break;
    }
  }
  if (idx < 0) {
    Serial.printf("PONS:SETTINGS_ERR,UNKNOWN_KEY,%s\r\n", key);
    return;
  }
  char old_val[MAX_SETTING_LENGTH];
  char new_val[MAX_SETTING_LENGTH];
  old_val[0] = '\0';
  new_val[0] = '\0';
  settings[idx].getter(old_val, sizeof(old_val));
  settings[idx].setter(value ? value : "");
  settings[idx].getter(new_val, sizeof(new_val));
  if (strcmp(old_val, new_val) != 0) {
    log_sdf("PC SETTING %s: %s -> %s", key, old_val, new_val);
  }
  Serial.printf("PONS:SETTINGS_OK,%s,%s\r\n", key, new_val);
  Serial.flush();
}

void serial_save_settings(const char* weight_kg) {
  ASSERT_SD_CORE1("serial_save_settings");
  if (!good_sd()) {
    Serial.println("PONS:SETTINGS_ERR,SD_NOT_READY");
    return;
  }
  float saved_weight = 0.0f;
  if (*weight_kg) {
    if (!read_airspeed_weight(weight_kg, saved_weight)) {
      Serial.println("PONS:SETTINGS_ERR,BAD_VALUE,airspeed_weight_kg");
      return;
    }
    saved_weight = roundf(saved_weight * 100.0f) / 100.0f;
  }
  webserial_prepare_sd();
  attitude_finish_settings_load();
  if (!(attitude_get_airspeed_min() < attitude_get_airspeed_max())) {
    log_sdf("ERR airspeed_min %.2f >= airspeed_max %.2f -> defaults %.2f..%.2f",
            attitude_get_airspeed_min(), attitude_get_airspeed_max(),
            AIRSPEED_MIN_MPS, AIRSPEED_MAX_MPS);
    attitude_set_airspeed_min(AIRSPEED_MIN_MPS);
    attitude_set_airspeed_max(AIRSPEED_MAX_MPS);
  }
  if (save_settings_file(saved_weight)) {
    const float old_weight = attitude_get_airspeed_weight_kg();
    if (saved_weight > 0.0f && saved_weight != old_weight) {
      attitude_set_airspeed_weight_kg(saved_weight);
      log_sdf("PC SETTING %s: %.2f -> %.2f", AIRSPEED_WEIGHT_KEY, old_weight, saved_weight);
    }
    log_sdf("PC SETTINGS SAVED (v0=%.2f k=%.2f range %.2f..%.2f weight=%.2fkg)",
            attitude_get_airspeed_v0(), attitude_get_airspeed_k(),
            attitude_get_airspeed_min(), attitude_get_airspeed_max(), attitude_get_airspeed_weight_kg());
    // パイロン座標（2026-11-23〜）と destinations.csv。settings.txt は書けたので、ここで失敗したときはそれと分かる印を返す。
    // パイロンで失敗したら destinations.csv は書かない
    if (!save_pilon_override_file()) Serial.println("PONS:SETTINGS_ERR,PILON_SAVE_FAILED");
    else if (!save_destcsv_file())   Serial.println("PONS:SETTINGS_ERR,DEST_SAVE_FAILED");
    else                             Serial.println("PONS:SETTINGS_SAVED,OK");
  } else {
    Serial.println("PONS:SETTINGS_ERR,SAVE_FAILED");
  }
  Serial.flush();
}

// ============================================================
// Web Serial: SD の整理（2026-11-25〜。Core1 専用）
//   PONS:WIPE_SCAN      一覧（ゴミ箱へ移すもの・残すもの・ゴミ箱の中身・空き容量）。本体の画面に番号を出す
//   PONS:WIPE           ログをゴミ箱へ移す（名前の付け替え。空き容量は増えない）
//   PONS:TRASH_EMPTY    ゴミ箱を空にする（ここだけが本当に消す）
//   PONS:TRASH_RESTORE  ゴミ箱の 1 回分を元の場所へ戻す
//   docs/pons_webserial_protocol.md §4 (10)。どれを扱うか・ゴミ箱の名前の決まりは src/sd_wipe_rules.h。
// 誤って消さないための仕掛け（Re:PONS の確認のダイアログに加えて、本体の側で）:
//   ・移す・空にするには、本体の画面の番号とパスワードが要る。番号は一覧を出したときに本体が決めて PC 接続の画面に出す
//     （機体・予備機・ボートは同じパスワードなので、つないでいる本体を取り違えたまま消さないため）。
//     5 分で切れ、1 回頼むと当たり外れにかかわらず使い切る（打ち直しで当てられない）。
//   ・パスワードは本体が照合する。値は settings.h の PONS_SD_WIPE_PASSWORD（Re:PONS は知らない）。
//     空なら受けない（WIPE_ERR,NO_PASSWORD）。続けて SDWIPE_MAX_WRONG 回違えたら再起動するまで受けない。
//   ・Re:PONS が見せた一覧（件数と名前の指紋）と、直前に数え直したものが違えば何もしない（WIPE_ERR,CHANGED）。
//   ・「消す」はゴミ箱へ移すだけ。戻すときも上書きしない（同じ名前があれば _r<回> を付ける）。
//   ・リプレイ中は移さない。再生中のファイルは開いたまま（replayFileStatic）なので。
//   ・止める（PONS:CANCEL・切断・本体のボタン・USB を抜く）と、次のファイルの前で止まる。
// ============================================================

static uint8_t s_wipe_wrong = 0;    // パスワードを続けて違えた回数（再起動で 0 に戻る。Core1 だけが触る）

static const char* sdwipe_dir_path(int d) {
  switch (d) {
  case SDWIPE_DIR_FLIGHT:   return REPLAY_FLIGHT_DIR;
  case SDWIPE_DIR_RECEIVED: return REPLAY_RECEIVED_DIR;
  case SDWIPE_DIR_IMURAW:   return IMULOG_DIR;
  default:                  return "/";
  }
}

static bool sdwipe_should_stop() {
  return webserial_cancel_requested || !webserial_connected || !usb_power_present();
}

// パスワードが本体にあって、続けて違えて止めていないか（番号を出す・受けるかの判断）
static bool sdwipe_password_usable() {
  return PONS_SD_WIPE_PASSWORD[0] != '\0' && s_wipe_wrong < SDWIPE_MAX_WRONG;
}

// ---- PC 接続の画面に出す番号と知らせ（Core1 が書き、Core0 が sdwipe_screen_get で読む。taskQueueMutex で守る）----
static int      s_code = -1;             // いま有効な番号（-1 = 無い）
static uint32_t s_code_expire_ms = 0;    // この時刻を過ぎたら使えない
static char     s_screen_msg[40] = "";   // 番号の下に出す知らせ（英字。本体に日本語の字は無い）
static volatile uint32_t s_screen_seq = 0;

static bool sdwipe_code_live_locked() {   // mutex の中で呼ぶ
  return s_code >= 0 && (int32_t)(s_code_expire_ms - millis()) > 0;
}

uint32_t sdwipe_screen_seq() { return s_screen_seq; }

void sdwipe_screen_get(int* code, char* msg, size_t msgsize) {
  mutex_enter_blocking(&taskQueueMutex);
  if (code) *code = sdwipe_code_live_locked() ? s_code : -1;
  if (msg && msgsize > 0) strlcpy(msg, s_screen_msg, msgsize);
  mutex_exit(&taskQueueMutex);
}

// 一覧を出したとき（Core1）: 有効な番号が無ければ新しく決め、期限を 5 分先へ延ばす（調べ直すたびに番号が変わらないように）。
// ★ 知らせは消さない（Re:PONS は操作のあとすぐ調べ直すので、消すと結果 "Moved 6 files" や "Wrong password" が見えない）
static void sdwipe_issue_code() {
  mutex_enter_blocking(&taskQueueMutex);
  if (!sdwipe_code_live_locked()) s_code = (int)(rp2040.hwrand32() % 10000UL);
  s_code_expire_ms = millis() + SDWIPE_CODE_TTL_MS;
  s_screen_seq++;
  mutex_exit(&taskQueueMutex);
}

// PC 接続に入り直したとき（Core0 の PONS:CONNECT）: 前の接続の番号と知らせを捨てる（つなぎ直した PC に前の番号を使わせない）
void sdwipe_screen_reset() {
  mutex_enter_blocking(&taskQueueMutex);
  s_code = -1;
  s_screen_msg[0] = '\0';
  s_screen_seq++;
  mutex_exit(&taskQueueMutex);
}

// 移す・空にするとき（Core1）: 有効な番号を返して使い切る（-1 = 無い・切れていた）
static int sdwipe_take_code() {
  mutex_enter_blocking(&taskQueueMutex);
  const int c = sdwipe_code_live_locked() ? s_code : -1;
  s_code = -1;
  s_screen_seq++;
  mutex_exit(&taskQueueMutex);
  return c;
}

static void sdwipe_screen_msg(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void sdwipe_screen_msg(const char* fmt, ...) {
  char buf[sizeof(s_screen_msg)];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  mutex_enter_blocking(&taskQueueMutex);
  strlcpy(s_screen_msg, buf, sizeof(s_screen_msg));
  s_screen_seq++;
  mutex_exit(&taskQueueMutex);
}

// ---- SD の空き容量（PONS:SDINFO の行。PONS:LIST と PONS:WIPE_SCAN の終わりに出す）----
// ★ 数えるのは PC 接続ごとに 1 回（と、ゴミ箱を空にしたあと）。FAT32 は FAT を全部読むので、32GB のカードで約 4MB。
//   SdFat の freeClusterCount() は 1 セクタずつ読む（数秒かかりうる）ので、FAT32 だけは 8 セクタずつまとめて読む（読むだけ）。
//   exFAT は割り当ての表が小さいので SdFat に任せる。
static bool     s_sdinfo_valid = false;
static uint32_t s_sdinfo_session = 0;
static uint32_t s_sdinfo_free_kb = 0, s_sdinfo_total_kb = 0;
static uint8_t  s_sdinfo_type = 0;

static bool sdinfo_count_free(uint32_t* out) {
  const uint32_t nclus = (uint32_t)SD.clusterCount();
  if (SD.fatType() == 32 && nclus > 0) {
    static uint32_t fatbuf[8 * 512 / 4];   // 8 セクタ。uint32_t にして 4 バイト境界にそろえる
    uint32_t sector = (uint32_t)SD.fatStartSector();
    const uint32_t last = nclus + 2;       // FAT の項目 0〜nclus+1（0・1 は予約。2 からがクラスタ）
    uint32_t entry = 0, freec = 0, reads = 0;
    while (entry < last) {
      uint32_t nsec = (last - entry + 127) / 128;
      if (nsec > 8) nsec = 8;
      if (!SD.card()->readSectors(sector, (uint8_t*)fatbuf, nsec)) return false;
      uint32_t n = nsec * 128;
      if (n > last - entry) n = last - entry;
      for (uint32_t i = 0; i < n; i++) {
        if (entry + i >= 2 && (fatbuf[i] & 0x0FFFFFFFUL) == 0) freec++;
      }
      entry += n;
      sector += nsec;
      if ((++reads & 31) == 0) { loop_sound(); yield(); }
    }
    *out = freec;
    return true;
  }
  const int32_t f = SD.freeClusterCount();
  if (f < 0) return false;
  *out = (uint32_t)f;
  return true;
}

// PONS:SDINFO,<空き KB>,<全体 KB>,<FAT の種類 12|16|32|64(exFAT)> / PONS:SDINFO,ERR
static void serial_print_sdinfo() {
  if (sdwipe_should_stop()) return;
  if (!s_sdinfo_valid || s_sdinfo_session != webserial_session) {
    uint32_t freec = 0;
    if (!sdinfo_count_free(&freec)) {
      Serial.println("PONS:SDINFO,ERR");
      return;
    }
    const uint64_t bpc = SD.bytesPerCluster();
    s_sdinfo_free_kb  = (uint32_t)((uint64_t)freec * bpc / 1024ULL);
    s_sdinfo_total_kb = (uint32_t)((uint64_t)SD.clusterCount() * bpc / 1024ULL);
    s_sdinfo_type     = SD.fatType();
    s_sdinfo_session  = webserial_session;
    s_sdinfo_valid    = true;
  }
  Serial.printf("PONS:SDINFO,%lu,%lu,%u\r\n", (unsigned long)s_sdinfo_free_kb, (unsigned long)s_sdinfo_total_kb,
                (unsigned)s_sdinfo_type);
}

// ---- ゴミ箱へ移すもの ----
// 移すファイルを走査の順（SDWIPE_DIR_* の順・フォルダの登録順）に on_file(path, size, cat) へ渡す。
// on_file が false を返したらそこで終える。on_keep(path, size) には、ログのフォルダ（data/・received/・imuraw/）の中で
// 名前の形が違うファイル（残すもの。過去大会のデータなど）を渡す。戻り値: 途中で止められた（sdwipe_should_stop）なら false。
// ★ 走査の順は、間に何も書かなければ毎回同じ（指紋を数え直して比べられるのはそのため）。
template <typename OnFile, typename OnKeep>
static bool sdwipe_walk(uint8_t mask, OnFile on_file, OnKeep on_keep) {
  for (int d = 0; d < SDWIPE_DIR_COUNT; d++) {
    const char* dpath = sdwipe_dir_path(d);
    FsFile dir = SD.open(dpath, O_RDONLY);
    if (!dir || !dir.isDirectory()) {   // まだ無いフォルダ（受信したことの無い機体の received/ など）
      if (dir) dir.close();
      continue;
    }
    uint32_t n = 0;
    while (true) {
      if (sdwipe_should_stop()) { dir.close(); return false; }
      FsFile e = dir.openNextFile();
      if (!e) break;
      char name[64];
      if (!e.getName(name, sizeof(name))) strlcpy(name, "(long name)", sizeof(name));   // 長すぎる名前は扱うものの形に合わない
      const bool isdir = e.isDirectory();
      const uint32_t sz = isdir ? 0 : (uint32_t)e.size();
      e.close();
      if (!isdir) {
        char path[SDWIPE_PATH_MAX];
        if (d == SDWIPE_DIR_ROOT) strlcpy(path, name, sizeof(path));
        else                      snprintf(path, sizeof(path), "%s/%s", dpath, name);
        const uint8_t cat = sdwipe_category(d, name);
        if (cat & mask) {
          if (!on_file(path, sz, cat)) { dir.close(); return true; }
        } else if (cat == 0 && d != SDWIPE_DIR_ROOT && name[0] != '.') {
          on_keep(path, sz);
        }
      }
      if ((++n & 15) == 0) { loop_sound(); yield(); }
    }
    dir.close();
  }
  return true;
}

// ---- ゴミ箱の中 ----
// trash/ の中のファイルを on_file(path, size) へ渡す（trash/<回>/… を深さ 2 まで。登録順・深さ優先）。only_batch を渡すと
// その回だけ（trash/ 直下のファイルは渡さない）。パスが SDWIPE_PATH_MAX に入らないファイルは渡さない（切り詰めた名前で
// 別のファイルを扱わない）。戻り値: 0 = 終わり / 1 = on_file が false を返して途中で終えた / -1 = 止められた
template <typename OnFile>
static int trash_walk_dir(const char* dpath, int depth, const char* only_batch, OnFile& on_file) {
  FsFile dir = SD.open(dpath, O_RDONLY);
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    return 0;
  }
  int ret = 0;
  uint32_t n = 0;
  while (ret == 0) {
    if (sdwipe_should_stop()) { ret = -1; break; }
    FsFile e = dir.openNextFile();
    if (!e) break;
    char name[64];
    const bool named = e.getName(name, sizeof(name)) > 0;
    const bool isdir = e.isDirectory();
    const uint32_t sz = isdir ? 0 : (uint32_t)e.size();
    e.close();
    if (!named) continue;
    char path[SDWIPE_PATH_MAX];
    const int len = snprintf(path, sizeof(path), "%s/%s", dpath, name);
    if (len <= 0 || len >= (int)sizeof(path)) continue;
    if (isdir) {
      if (depth >= 2) continue;   // 本体が作るのは trash/<回>/<フォルダ>/<ファイル> まで
      if (depth == 0 && only_batch && !sdwipe_ieq(name, only_batch)) continue;
      ret = trash_walk_dir(path, depth + 1, only_batch, on_file);
    } else {
      if (depth == 0 && only_batch) continue;
      if (!on_file(path, sz)) ret = 1;
    }
    if ((++n & 15) == 0) { loop_sound(); yield(); }
  }
  dir.close();
  return ret;
}
template <typename OnFile>
static bool trash_walk(const char* only_batch, OnFile on_file) {   // 止められたら false
  return trash_walk_dir(SDWIPE_TRASH_DIR, 0, only_batch, on_file) >= 0;
}

// path の中の空になったフォルダを消し、最後に path そのものも空なら消す（深さ 2 まで）。中にファイルが残るフォルダはそのまま。
// ★ 開いているフォルダの中身を消しながら読み進めない（8 件ずつ名前を控えて閉じてから。残ったフォルダの数だけ次の周で飛ばす）
static void trash_prune(const char* path, int depth) {
  static char names[3][8][32];
  if (depth < 0 || depth > 2) return;
  uint32_t skip = 0;
  for (int round = 0; round < 250; round++) {
    FsFile dir = SD.open(path, O_RDONLY);
    if (!dir || !dir.isDirectory()) {
      if (dir) dir.close();
      return;
    }
    int n = 0;
    uint32_t sk = skip;
    while (n < 8) {
      FsFile e = dir.openNextFile();
      if (!e) break;
      char nm[32];
      const bool named = e.getName(nm, sizeof(nm)) > 0;
      const bool isd = e.isDirectory();
      e.close();
      if (!isd || !named) continue;
      if (sk > 0) { sk--; continue; }
      strlcpy(names[depth][n++], nm, sizeof(names[depth][0]));
    }
    dir.close();
    if (n == 0) break;
    for (int i = 0; i < n; i++) {
      char child[SDWIPE_PATH_MAX];
      const int len = snprintf(child, sizeof(child), "%s/%s", path, names[depth][i]);
      if (len <= 0 || len >= (int)sizeof(child)) { skip++; continue; }
      if (depth < 2) trash_prune(child, depth + 1);   // 中を片付けて、空なら child も消える
      else           SD.rmdir(child);
      if (SD.exists(child)) skip++;                   // 残った（中にファイルがある）
    }
    loop_sound();
    yield();
  }
  SD.rmdir(path);   // 空なら消える。中身があれば失敗するだけ
}

// ゴミ箱の次の回の通し番号（1〜）。trash がファイルなど使えなければ -1
static int trash_next_batch_no() {
  FsFile dir = SD.open(SDWIPE_TRASH_DIR, O_RDONLY);
  if (!dir) return 1;
  if (!dir.isDirectory()) { dir.close(); return -1; }
  int maxn = 0;
  while (true) {
    FsFile e = dir.openNextFile();
    if (!e) break;
    char nm[32];
    const bool named = e.getName(nm, sizeof(nm)) > 0;
    const bool isd = e.isDirectory();
    e.close();
    if (named && isd) {
      const int k = sdwipe_batch_number(nm);
      if (k > maxn) maxn = k;
    }
  }
  dir.close();
  return maxn + 1;
}

// trash/<回>/<rel> を元の場所へ戻すときの行き先。本体が書いた名前の形でなければ false（ゴミ箱に残す）。
// batch_len は回の名前の長さ（walk が大文字・小文字を区別せずに選んだので、名前そのものでなく長さで切る）
static bool trash_restore_target(const char* path, size_t batch_len, char* dst, size_t dstsz,
                                 char* name_out, size_t namesz, int* dir_idx) {
  const size_t pre = strlen(SDWIPE_TRASH_DIR) + 1 + batch_len + 1;   // "trash/<回>/"
  if (strlen(path) <= pre) return false;
  const char* rel = path + pre;
  const char* slash = strchr(rel, '/');
  int d = SDWIPE_DIR_ROOT;
  const char* name = rel;
  if (slash) {
    char sub[16];
    const size_t sl = (size_t)(slash - rel);
    if (sl == 0 || sl >= sizeof(sub)) return false;
    memcpy(sub, rel, sl);
    sub[sl] = '\0';
    d = -1;
    for (int k = SDWIPE_DIR_FLIGHT; k < SDWIPE_DIR_COUNT; k++) {
      if (sdwipe_ieq(sub, sdwipe_dir_path(k))) { d = k; break; }
    }
    if (d < 0) return false;
    name = slash + 1;
  }
  if (sdwipe_category(d, name) == 0) return false;
  int len;
  if (d == SDWIPE_DIR_ROOT) len = snprintf(dst, dstsz, "%s", name);
  else                      len = snprintf(dst, dstsz, "%s/%s", sdwipe_dir_path(d), name);
  if (len <= 0 || (size_t)len >= dstsz) return false;
  if (strlcpy(name_out, name, namesz) >= namesz) return false;
  *dir_idx = d;
  return true;
}

// 番号とパスワードを確かめる（ゴミ箱へ移す・空にする）。だめなら WIPE_ERR を出して false。
// ★ 番号は当たり外れにかかわらずここで使い切る（打ち直しで当てられない。Re:PONS は調べ直して新しい番号を出させる）。
//   番号が違うときはパスワードを見ない（違えた回数に数えない。取り違えた本体や打ち間違いでロックしない）。
static bool sdwipe_check_auth(uint16_t code_given, const char* password) {
  if (PONS_SD_WIPE_PASSWORD[0] == '\0') { Serial.println("PONS:WIPE_ERR,NO_PASSWORD"); return false; }
  if (s_wipe_wrong >= SDWIPE_MAX_WRONG) { Serial.println("PONS:WIPE_ERR,LOCKED");      return false; }
  const int code = sdwipe_take_code();
  if (code < 0) {
    sdwipe_screen_msg("Code expired - check again");
    Serial.println("PONS:WIPE_ERR,NO_CODE");
    return false;
  }
  if (code != (int)code_given) {
    log_sdf("PC SD WIPE: wrong screen code");
    sdwipe_screen_msg("Wrong code - check again");
    Serial.println("PONS:WIPE_ERR,BAD_CODE");
    return false;
  }
  if (!sdwipe_password_match(PONS_SD_WIPE_PASSWORD, password)) {
    s_wipe_wrong++;
    const bool locked = s_wipe_wrong >= SDWIPE_MAX_WRONG;
    log_sdf("PC SD WIPE: wrong password (%u/%u)%s", (unsigned)s_wipe_wrong, (unsigned)SDWIPE_MAX_WRONG,
            locked ? " -> refuse until reboot" : "");
    if (locked) {
      sdwipe_screen_msg("Locked until restart");
      Serial.println("PONS:WIPE_ERR,LOCKED");
    } else {
      sdwipe_screen_msg("Wrong password (%u left)", (unsigned)(SDWIPE_MAX_WRONG - s_wipe_wrong));
      Serial.printf("PONS:WIPE_ERR,BAD_PASSWORD,%u\r\n", (unsigned)(SDWIPE_MAX_WRONG - s_wipe_wrong));
    }
    return false;
  }
  s_wipe_wrong = 0;
  return true;
}

// 進み具合（0.25 秒ごとに PC と本体の画面へ）。1 件ごとに呼ぶ
struct SdWipeProgress {
  const char* what;          // 本体の画面の言葉（"Moving to trash" など）
  uint32_t last_ms;
  void operator()(uint32_t processed, uint32_t total) {
    if ((uint32_t)(millis() - last_ms) >= 250) {
      last_ms = millis();
      Serial.printf("PONS:WIPE_PROGRESS,%lu,%lu\r\n", (unsigned long)processed, (unsigned long)total);
      sdwipe_screen_msg("%s %lu/%lu", what, (unsigned long)processed, (unsigned long)total);
    }
    loop_sound();
    yield();
  }
};

// PONS:WIPE_SCAN,<mask> — 一覧を返して本体の画面に番号を出す（何も動かさない）。
//   PONS:WIPE_FILE,<種類>,<バイト数>,<パス> / PONS:WIPE_KEEP,<バイト数>,<パス> / PONS:TRASH_FILE,<バイト数>,<パス> /
//   PONS:SDINFO,... / PONS:WIPE_SCAN_END,<mask>,<件数>,<指紋>,<ゴミ箱の件数>,<ゴミ箱の指紋>,<NONE|あと何回>,<OK|STOPPED>
void serial_wipe_scan(uint8_t mask) {
  ASSERT_SD_CORE1("serial_wipe_scan");
  if (!good_sd()) {
    Serial.println("PONS:WIPE_ERR,SD_NOT_READY");
    return;
  }
  webserial_prepare_sd();   // 開いているログを閉じる（大きさを書き切った値で出す。PONS:LIST と同じ）
  uint32_t count = 0, fp = SDWIPE_FP_INIT;
  bool ok = sdwipe_walk(mask,
      [&](const char* path, uint32_t sz, uint8_t cat) {
        count++;
        fp = sdwipe_fp_add(fp, path);
        Serial.printf("PONS:WIPE_FILE,%u,%lu,%s\r\n", (unsigned)cat, (unsigned long)sz, path);
        return true;
      },
      [&](const char* path, uint32_t sz) {
        Serial.printf("PONS:WIPE_KEEP,%lu,%s\r\n", (unsigned long)sz, path);
      });
  uint32_t tcount = 0, tfp = SDWIPE_FP_INIT;
  if (ok) {
    ok = trash_walk(nullptr, [&](const char* path, uint32_t sz) {
      tcount++;
      tfp = sdwipe_fp_add(tfp, path);
      Serial.printf("PONS:TRASH_FILE,%lu,%s\r\n", (unsigned long)sz, path);
      return true;
    });
  }
  if (ok) serial_print_sdinfo();
  // 番号は、パスワードが使えるときだけ出す（使えなければ出しても意味が無い）
  if (ok && sdwipe_password_usable()) sdwipe_issue_code();
  // パスワードの状態: NONE = 本体に設定が無い / 0 = 違え続けたので再起動まで受けない / それ以外 = あと何回
  char pw[8];
  if (PONS_SD_WIPE_PASSWORD[0] == '\0') strlcpy(pw, "NONE", sizeof(pw));
  else snprintf(pw, sizeof(pw), "%u", (unsigned)(SDWIPE_MAX_WRONG - s_wipe_wrong));
  // 止められても終わりの行は出す（Re:PONS が「走査中」から抜ける印。PONS:LIST の LIST_END と同じ）
  if (usb_power_present()) {
    Serial.printf("PONS:WIPE_SCAN_END,%u,%lu,%08lX,%lu,%08lX,%s,%s\r\n", (unsigned)mask, (unsigned long)count,
                  (unsigned long)fp, (unsigned long)tcount, (unsigned long)tfp, pw, ok ? "OK" : "STOPPED");
  }
  Serial.flush();
}

// PONS:WIPE,<mask>,<件数>,<指紋>,<番号>,<日時>,<パスワード> — 確かめてからゴミ箱（trash/<回>/）へ移す。
//   PONS:WIPE_PROGRESS,<済んだ数>,<全部> / PONS:WIPE_DONE,<移した数>,<移せなかった数>,<OK|STOPPED>,<回の名前> /
//   PONS:WIPE_ERR,<SD_NOT_READY|REPLAY|NO_PASSWORD|LOCKED|NO_CODE|BAD_CODE|BAD_PASSWORD,<あと何回>|CHANGED|TRASH_FULL|TRASH_FAILED>
void serial_wipe(const Task& tk) {
  ASSERT_SD_CORE1("serial_wipe");
  const auto& a = tk.serialWipeArgs;
  // ★ パスワードは log.txt にもデバッグ出力にも書かない（RAM から消す手間はかけない。照合する値が本体の FLASH に平文である）
  if (!good_sd())      { Serial.println("PONS:WIPE_ERR,SD_NOT_READY"); return; }
  if (getReplayMode()) { Serial.println("PONS:WIPE_ERR,REPLAY");       return; }
  if (!sdwipe_check_auth(a.code, a.password)) return;

  // ★ 開いているログ（log.txt・飛行 CSV・受信 CSV・生 IMU）を閉じてから移す。開いたまま名前を付け替えると、あとで閉じるときに
  //   ゴミ箱のファイルへ書く（log.txt なら記録がゴミ箱の中へ続く）。ここから移し終えるまで log_sdf() を呼ばない（log.txt を開き直してしまう）。
  webserial_prepare_sd();

  // 確かめた一覧と同じか（件数と名前の指紋）
  uint32_t count = 0, fp = SDWIPE_FP_INIT;
  if (!sdwipe_walk(a.mask,
          [&](const char* path, uint32_t, uint8_t) { count++; fp = sdwipe_fp_add(fp, path); return true; },
          [](const char*, uint32_t) {})) {
    if (usb_power_present()) Serial.println("PONS:WIPE_DONE,0,0,STOPPED,-");
    return;
  }
  if (count != a.count || fp != a.fp) {
    log_sdf("PC SD WIPE: refused, files changed since the check (now %lu files, checked %lu)",
            (unsigned long)count, (unsigned long)a.count);
    sdwipe_screen_msg("SD changed - check again");
    Serial.println("PONS:WIPE_ERR,CHANGED");
    return;
  }
  if (count == 0) {
    Serial.println("PONS:WIPE_DONE,0,0,OK,-");
    return;
  }

  // ゴミ箱の回のフォルダ（trash/003_20261125-1430）
  const int no = trash_next_batch_no();
  char bname[SDWIPE_BATCH_NAME_MAX + 1];
  if (no < 1 || no > SDWIPE_BATCH_MAX || !sdwipe_batch_name(no, a.stamp, bname, sizeof(bname))) {
    log_sdf("PC SD WIPE: trash full or unusable (next no %d)", no);
    sdwipe_screen_msg("Trash full - empty it first");
    Serial.println("PONS:WIPE_ERR,TRASH_FULL");
    return;
  }
  char bdir[SDWIPE_PATH_MAX];
  snprintf(bdir, sizeof(bdir), "%s/%s", SDWIPE_TRASH_DIR, bname);
  if (SD.exists(bdir) || !SD.mkdir(bdir, true)) {
    log_sdf("PC SD WIPE: cannot make %s", bdir);
    sdwipe_screen_msg("Cannot make trash folder");
    Serial.println("PONS:WIPE_ERR,TRASH_FAILED");
    return;
  }

  // 移す（手順と、走査しながら移さない理由は src/sd_wipe_rules.h の sdwipe_delete_batched）
  char last_parent[SDWIPE_PATH_MAX] = "";
  Serial.printf("PONS:WIPE_PROGRESS,0,%lu\r\n", (unsigned long)count);
  SdWipeProgress prog{ "Moving to trash", millis() };
  const SdWipeResult r = sdwipe_delete_batched(count,
      [&](auto fn) {
        return sdwipe_walk(a.mask, [&](const char* path, uint32_t sz, uint8_t) { return fn(path, sz); },
                           [](const char*, uint32_t) {});
      },
      [&](const char* path) -> bool {
        char dst[SDWIPE_PATH_MAX];
        const int len = snprintf(dst, sizeof(dst), "%s/%s", bdir, path);
        if (len <= 0 || len >= (int)sizeof(dst)) return false;
        // 行き先のフォルダ（trash/<回> か trash/<回>/<data など>）。フォルダが変わったときだけ確かめる
        char parent[SDWIPE_PATH_MAX];
        strlcpy(parent, dst, sizeof(parent));
        char* sl = strrchr(parent, '/');
        if (!sl) return false;
        *sl = '\0';
        if (strcmp(parent, last_parent) != 0) {
          if (!SD.exists(parent) && !SD.mkdir(parent, true)) return false;
          strlcpy(last_parent, parent, sizeof(last_parent));
        }
        return SD.rename(path, dst);
      },
      []() { return sdwipe_should_stop(); },
      prog);

  // ここから log.txt へ書いてよい（log.txt を移したなら、新しい log.txt の最初の行になる）
  if (r.done == 0) {
    // 1 つも移せなかった回のフォルダは残さない（中に作った空の data/ なども一緒に。ゴミ箱が空なら trash も）
    trash_prune(bdir, 1);
    SD.rmdir(SDWIPE_TRASH_DIR);
  }
  log_sdf("PC SD WIPE: mask=0x%02X moved %lu of %lu files (%lu KB) to %s, failed %lu%s", (unsigned)a.mask,
          (unsigned long)r.done, (unsigned long)count, (unsigned long)(r.freed / 1024), bdir, (unsigned long)r.failed,
          r.stopped ? ", stopped" : "");
  if (r.failed == 0 && !r.stopped) sdwipe_screen_msg("Moved %lu files to trash", (unsigned long)r.done);
  else sdwipe_screen_msg("Moved %lu, failed %lu%s", (unsigned long)r.done, (unsigned long)r.failed, r.stopped ? " (stop)" : "");
  if (usb_power_present()) {
    Serial.printf("PONS:WIPE_DONE,%lu,%lu,%s,%s\r\n", (unsigned long)r.done, (unsigned long)r.failed,
                  r.stopped ? "STOPPED" : "OK", r.done > 0 ? bname : "-");
  }
  Serial.flush();
}

// PONS:TRASH_EMPTY,<件数>,<指紋>,<番号>,<パスワード> — 確かめてからゴミ箱の中を全部消す（ここだけが本当に消す）。
//   PONS:WIPE_PROGRESS,... / PONS:TRASH_EMPTY_DONE,<消した数>,<消せなかった数>,<OK|STOPPED> / PONS:WIPE_ERR,...（PONS:WIPE と同じ）
void serial_trash_empty(const Task& tk) {
  ASSERT_SD_CORE1("serial_trash_empty");
  const auto& a = tk.serialWipeArgs;
  if (!good_sd()) { Serial.println("PONS:WIPE_ERR,SD_NOT_READY"); return; }
  if (!sdwipe_check_auth(a.code, a.password)) return;
  webserial_prepare_sd();

  uint32_t count = 0, fp = SDWIPE_FP_INIT;
  if (!trash_walk(nullptr, [&](const char* path, uint32_t) { count++; fp = sdwipe_fp_add(fp, path); return true; })) {
    if (usb_power_present()) Serial.println("PONS:TRASH_EMPTY_DONE,0,0,STOPPED");
    return;
  }
  if (count != a.count || fp != a.fp) {
    log_sdf("PC SD TRASH EMPTY: refused, trash changed since the check (now %lu files, checked %lu)",
            (unsigned long)count, (unsigned long)a.count);
    sdwipe_screen_msg("Trash changed - check again");   // 枠（224px）に入る長さ
    Serial.println("PONS:WIPE_ERR,CHANGED");
    return;
  }

  Serial.printf("PONS:WIPE_PROGRESS,0,%lu\r\n", (unsigned long)count);
  SdWipeProgress prog{ "Emptying trash", millis() };
  const SdWipeResult r = sdwipe_delete_batched(count,
      [&](auto fn) { return trash_walk(nullptr, [&](const char* path, uint32_t sz) { return fn(path, sz); }); },
      [](const char* path) { return SD.remove(path); },
      []() { return sdwipe_should_stop(); },
      prog);
  if (!r.stopped) trash_prune(SDWIPE_TRASH_DIR, 0);   // 空になったフォルダ（trash も）を消す
  s_sdinfo_valid = false;                               // 空き容量が変わった（次の一覧で数え直す）

  log_sdf("PC SD TRASH EMPTY: deleted %lu of %lu files (%lu KB), failed %lu%s", (unsigned long)r.done,
          (unsigned long)count, (unsigned long)(r.freed / 1024), (unsigned long)r.failed, r.stopped ? ", stopped" : "");
  if (r.failed == 0 && !r.stopped) sdwipe_screen_msg("Trash emptied: %lu files", (unsigned long)r.done);
  else sdwipe_screen_msg("Deleted %lu, failed %lu%s", (unsigned long)r.done, (unsigned long)r.failed, r.stopped ? " (stop)" : "");
  if (usb_power_present()) {
    Serial.printf("PONS:TRASH_EMPTY_DONE,%lu,%lu,%s\r\n", (unsigned long)r.done, (unsigned long)r.failed,
                  r.stopped ? "STOPPED" : "OK");
  }
  Serial.flush();
}

// PONS:TRASH_RESTORE,<回の名前> — ゴミ箱の 1 回分を元の場所へ戻す（上書きしない。番号・パスワードは要らない＝何も消さない）。
//   本体が書いた名前の形のファイルだけ戻す（ほかはゴミ箱に残す）。同じ名前が既にあれば "_r<回>" を付けて戻し、それも在れば残す。
//   PONS:WIPE_PROGRESS,... / PONS:TRASH_RESTORE_DONE,<戻した数>,<名前を変えて戻した数>,<残した数>,<OK|STOPPED> /
//   PONS:WIPE_ERR,<SD_NOT_READY|BAD_ARG|NOT_FOUND>
void serial_trash_restore(const Task& tk) {
  ASSERT_SD_CORE1("serial_trash_restore");
  const char* batch = tk.serialWipeArgs.batch;
  if (!good_sd()) { Serial.println("PONS:WIPE_ERR,SD_NOT_READY"); return; }
  if (!sdwipe_batch_arg_ok(batch)) { Serial.println("PONS:WIPE_ERR,BAD_ARG"); return; }
  webserial_prepare_sd();   // log.txt を閉じる（無ければ戻した log.txt に、このあとの行が続く）
  char bdir[SDWIPE_PATH_MAX];
  snprintf(bdir, sizeof(bdir), "%s/%s", SDWIPE_TRASH_DIR, batch);
  {
    FsFile d = SD.open(bdir, O_RDONLY);
    const bool isdir = d && d.isDirectory();
    if (d) d.close();
    if (!isdir) { Serial.println("PONS:WIPE_ERR,NOT_FOUND"); return; }
  }
  const size_t blen = strlen(batch);
  const int bno = sdwipe_batch_number(batch);

  // 戻せるもの（本体が書いた名前の形）と、残すもの
  uint32_t count = 0, other = 0;
  if (!trash_walk(batch, [&](const char* path, uint32_t) {
        char dst[SDWIPE_PATH_MAX], nm[64];
        int d;
        if (trash_restore_target(path, blen, dst, sizeof(dst), nm, sizeof(nm), &d)) count++;
        else other++;
        return true;
      })) {
    if (usb_power_present()) Serial.println("PONS:TRASH_RESTORE_DONE,0,0,0,STOPPED");
    return;
  }

  uint32_t restored = 0, renamed = 0;
  Serial.printf("PONS:WIPE_PROGRESS,0,%lu\r\n", (unsigned long)count);
  SdWipeProgress prog{ "Restoring", millis() };
  const SdWipeResult r = sdwipe_delete_batched(count,
      [&](auto fn) {
        return trash_walk(batch, [&](const char* path, uint32_t sz) {
          char dst[SDWIPE_PATH_MAX], nm[64];
          int d;
          if (!trash_restore_target(path, blen, dst, sizeof(dst), nm, sizeof(nm), &d)) return true;   // 戻さないものは飛ばす
          return fn(path, sz);
        });
      },
      [&](const char* path) -> bool {
        char dst[SDWIPE_PATH_MAX], nm[64];
        int d;
        if (!trash_restore_target(path, blen, dst, sizeof(dst), nm, sizeof(nm), &d)) return false;
        if (d != SDWIPE_DIR_ROOT && !SD.exists(sdwipe_dir_path(d)) && !SD.mkdir(sdwipe_dir_path(d), true)) return false;
        if (!SD.exists(dst)) {
          if (!SD.rename(path, dst)) return false;
          restored++;
          return true;
        }
        // 同じ名前が在る（log.txt・その起動の CSV など）: 上書きせず "_r<回>" を付けて戻す
        char alt[64], dst2[SDWIPE_PATH_MAX];
        if (!sdwipe_restore_name(nm, bno, alt, sizeof(alt))) return false;
        const int len = (d == SDWIPE_DIR_ROOT) ? snprintf(dst2, sizeof(dst2), "%s", alt)
                                               : snprintf(dst2, sizeof(dst2), "%s/%s", sdwipe_dir_path(d), alt);
        if (len <= 0 || len >= (int)sizeof(dst2) || SD.exists(dst2)) return false;
        if (!SD.rename(path, dst2)) return false;
        renamed++;
        return true;
      },
      []() { return sdwipe_should_stop(); },
      prog);
  trash_prune(bdir, 1);         // 空になった回のフォルダを消す
  SD.rmdir(SDWIPE_TRASH_DIR);   // ゴミ箱が空なら trash も消す（中身があれば失敗するだけ）

  const uint32_t left = other + (count - r.done);
  log_sdf("PC SD TRASH RESTORE %s: restored %lu (renamed %lu), left %lu%s", batch, (unsigned long)r.done,
          (unsigned long)renamed, (unsigned long)left, r.stopped ? ", stopped" : "");
  sdwipe_screen_msg("Restored %lu files%s", (unsigned long)r.done, left > 0 ? " (some left)" : "");
  if (usb_power_present()) {
    Serial.printf("PONS:TRASH_RESTORE_DONE,%lu,%lu,%lu,%s\r\n", (unsigned long)restored, (unsigned long)renamed,
                  (unsigned long)left, r.stopped ? "STOPPED" : "OK");
  }
  Serial.flush();
}

// 起動時ロゴ BMP 読み込みタスクを生成する（引数なし、ファイル名はハードコード）

// ※ 起動ロゴは src/flashdata/logo_data.cpp（FLASH）へ移した。
//   SD の logo.bmp を読む仕組みと BMP ヘッダー構造体はもう使わないので削除した。
//   SD が読めない機体でもロゴが出るようになり、起動時の 1.9 秒待ちと
//   logo_sprite の RAM 24KB も不要になっている。

