// ============================================================
// File    : airdata.cpp
// Project : PONS v7 (Pilot Oriented Navigation System for HPA)
// Role    : 大気データ取得の実装。
//           気圧センサー MS5611（I2C接続）から気圧・気温を読み取り、
//           気圧高度を算出する。airdata_update() をループから毎回呼ぶ
//           ステートマシン方式で非ブロッキング動作する。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/09/23
// ============================================================
#include <Wire.h>
#include "airdata.h"
#include "link.h"
#include "e220.h"    // e220_rf_active_since（無線が動いていた間の気圧サンプルを捨てる。2026-11-13〜）
#include "mysd.h"
#include "gnss.h"    // replay_has_value / replay_get_pressure （リプレイ時の気圧差し替え）
#include "imu.h"     // imu_kalman_reinit（MS5611 が戻ったときにバリオの KF を入れ直す）
// MS5611 の I2C アドレス（SDO=VCC の場合は 0x76）
#define MS5611_ADDR 0x77

// MS5611 コマンドバイト定義（データシート Table 1 より）
#define CMD_RESET      0x1E  // リセットコマンド（PROM 読み出し失敗時のリカバリーにだけ使う）
#define CMD_READ_PROM  0xA0  // PROM 読み出しコマンドの先頭アドレス。係数番号を左シフトして加算する
#define CMD_CONVERT_D1 0x48  // 気圧 ADC 変換コマンド（OSR=4096: 最高精度、変換時間 ≈ 9ms）
#define CMD_CONVERT_D2 0x58  // 温度 ADC 変換コマンド（OSR=4096）
#define CMD_ADC_READ   0x00  // ADC 変換結果読み出しコマンド

// OSR=4096 の最大変換時間は 9.04ms。余裕を持たせて 12ms 待つ。
// D1変換(12ms) + D2変換(12ms) = 24ms サイクル → 約 42Hz
#define OSR_DELAY_MS   12

// i2c0 バスを使用（SDA=GPIO32, SCL=GPIO33）。
// RP2350 の Wire ライブラリはデフォルトで i2c0 を使うが、ピン番号が異なるため明示的に指定。
TwoWire myWire(i2c0, 32, 33);
#define I2C0_SDA_PIN 32   // myWire の SDA / SCL（上の 2 つ。バスを空けるときに GPIO として叩く）
#define I2C0_SCL_PIN 33

// i2c0 のバスを空ける（2026-11-14）。相手が SDA を Low に握ったまま（転送の途中で止まった・電源の瞬断）なら、
// SCL を最大 9 回叩いて相手にバイトを吐き切らせ、STOP を出す（Wire の時間切れのときの復旧と同じ手順）。
// ★ 呼ぶのは myWire を止めている間（begin の前・end の後）だけ。戻り値: SDA が Low だったか（叩いたか）。
static bool i2c0_bus_clear() {
    pinMode(I2C0_SDA_PIN, INPUT_PULLUP);
    pinMode(I2C0_SCL_PIN, INPUT_PULLUP);
    if (digitalRead(I2C0_SDA_PIN) == HIGH) return false;
    pinMode(I2C0_SCL_PIN, OUTPUT);
    for (int i = 0; i < 9 && digitalRead(I2C0_SDA_PIN) == LOW; i++) {
        digitalWrite(I2C0_SCL_PIN, LOW);  delayMicroseconds(5);
        digitalWrite(I2C0_SCL_PIN, HIGH); delayMicroseconds(5);
    }
    if (digitalRead(I2C0_SDA_PIN) == HIGH) {   // 放した: STOP（SCL High のまま SDA を Low → High）
        pinMode(I2C0_SDA_PIN, OUTPUT);
        digitalWrite(I2C0_SDA_PIN, LOW);  delayMicroseconds(5);
        digitalWrite(I2C0_SDA_PIN, HIGH); delayMicroseconds(5);
    }
    pinMode(I2C0_SDA_PIN, INPUT_PULLUP);
    pinMode(I2C0_SCL_PIN, INPUT_PULLUP);
    return true;
}
static bool s_boot_bus_cleared = false;   // 起動時にバスを空けた（ログは enqueueTask が使えるようになってから出す）

// MS5611 の工場出荷時キャリブレーション係数（PROM から読み出し）
// C[0]: 製造データ（未使用）, C[1]-C[6]: 温度・気圧補正用係数
uint16_t C[7];

// ----------------------------
// ステートマシン用 内部状態
// ----------------------------

// MS5611_IDLE   : 次の変換を開始できる状態
// MS5611_WAIT_D1: D1（気圧）変換完了待ち
// MS5611_WAIT_D2: D2（温度）変換完了待ち
enum MS5611State { MS5611_IDLE, MS5611_WAIT_D1, MS5611_WAIT_D2 };

static MS5611State ms5611_state  = MS5611_IDLE;
static uint32_t    convert_start = 0;    // 変換コマンド送信時刻 [ms]
static uint32_t    D1_raw        = 0;    // 気圧 ADC 生値（WAIT_D2 ステートで使用）
static uint32_t    last_D2_raw   = 0;    // D2（温度）ADC 生値

// airdata_update() が true を返すたびに更新される最新計測値
static float last_temperature = 0.0f;  // [℃]
static float last_pressure    = 0.0f;  // [hPa]
static float last_altitude    = 0.0f;  // [m]（VSPEED_WINDOW_MS ウィンドウ平均値）

// オーバーサンプリング ウィンドウ幅 [ms]。
// 短くすると vspeed の応答が速くなるがノイズが増える。
// 長くすると平滑化されるがバリオの反応が遅くなる。
#define VSPEED_WINDOW_MS 250

// 垂直速度 (vspeed) 計算用: ウィンドウ トリム平均によるオーバーサンプリング
// 24ms周期（D1+D2）のサンプルを VSPEED_WINDOW_MS 分バッファに蓄積し、挿入ソート後に
// 上下 2 サンプルずつ棄却したトリム平均で代表値を求める。
// プロペラ（135rpm 2枚ペラ）が ~4.5Hz で干渉して生じる周期的外れ値を除去するのが目的。
//
// ※ 棄却率は固定 2 サンプルなので、窓のサンプル数で変わる。
//   VSPEED_WINDOW_MS=250 では 250/24 ≒ 10 サンプルなので上下 20%。
//   窓幅を変えたらこの数字も変わることに注意（以前は 500ms 前提のコメントが残っていた）。
// ★ 2026-11-13〜 48: 無線のせいでサンプルが足りない窓は最大 BARO_WIN_EXTEND_MAX 窓ぶん（750ms ≒ 33 サンプル）延ばすため
#define ALT_WIN_BUF_SIZE 48             // 24ms周期×250ms ≒ 10 サンプル。延ばした窓と余裕込みで 48
static float alt_win_buf[ALT_WIN_BUF_SIZE]; // ウィンドウ内の高度サンプルバッファ
// 各サンプルの印（2026-11-13〜。settings.h の BARO_SPIKE_REJECT_M / BARO_RF_BLANK_ENABLED）。**両方立つこともある**
// （無線の間でも外れ値の判定は必ずする。全部で平均に落ちたときに、無線の間の外れ値だけは除けるように）。
enum : uint8_t { BARO_SMP_OK = 0, BARO_SMP_SPIKE = 1, BARO_SMP_RF = 2 };
static uint8_t alt_win_kind[ALT_WIN_BUF_SIZE];
static uint32_t s_d1_start_ms = 0;          // いまのサンプルの D1（気圧）変換を始めた時刻 [ms]
static float    s_last_raw_p  = 0.0f;       // 捨てたものも含めて最後のサンプルの気圧・気温（全部使った窓で使う）
static float    s_last_raw_t  = 0.0f;
static uint8_t  s_last_raw_kind = BARO_SMP_OK;   // そのサンプルの印（全部で平均に落ちた窓で、使った段のものか見る。BUG-78）
static uint32_t s_cnt_spike = 0, s_cnt_rf = 0, s_cnt_fb = 0;   // 60 秒ログ用（読むと 0 に戻す）
static int   alt_win_count = 0;             // バッファ内の有効サンプル数
static float alt_win_prev  = 0.0f;          // 直前ウィンドウのトリム平均高度 [m]（GND相対）
// 直前ウィンドウを閉じた時刻 [ms]。vspeed は「窓が隣り合っている」前提で
// (差分 ÷ 窓幅) としていたが、I2C が途絶えて窓が飛ぶとその前提が崩れ、
// 何秒も前の高度との差を 1 窓分の時間で割って**巨大な偽の昇降率**が出る。
// 実経過時間で割り、飛びすぎていたら更新しない。
static unsigned long alt_win_prev_ms = 0;
// ★ 「まだ 1 窓目」の判定に alt_win_prev != 0.0f を使ってはいけない。
//   0.0m は起動地点そのものを指す**正当な高度値**なので、番兵として不適切。
//   専用のフラグで持つ。
static bool  alt_win_prev_valid = false;
static float last_vspeed   = 0.0f;          // 最新の垂直速度 [m/s]
static unsigned long last_vspeed_update_ms = 0; // 最後に vspeed が正常更新された時刻 [ms]
                                                // I2C エラー等で途絶えた場合のタイムアウト判定に使う
static float last_win_hz      = 0.0f;       // 直前ウィンドウの総サンプル数から算出した更新レート [Hz]
static unsigned long win_start = 0;         // 現在ウィンドウ開始時刻 [ms]

// 起動時を 0m 基準とするグランドレベル
static float   ground_alt_abs  = 0.0f;  // 起動時の絶対高度（標準大気基準）[m]
static float   ground_pressure = 0.0f;  // 起動時の気圧 [hPa]（グランドレベル確定時点の計測値）
static bool    ground_set      = false; // グランドレベル確定済みフラグ

// MS5611 の接続・初期化が正常に完了しているかどうか
// airdata_setup() で設定され、airdata_update() / get_airdata_ok() で参照される
static bool ms5611_ok = false;
// 連続失敗回数。MS5611_FAIL_LIMIT を超えたら ms5611_ok を落として通信をやめる。
// 成功するたびに 0 に戻すので、たまの 1 回のエラーでは落ちない。
static int  ms5611_fail_count = 0;
// 最後に復旧を試みた時刻 [ms]（0 = まだ一度も試していない）
static unsigned long ms5611_recovery_ms = 0;

// ----------------------------
// I2C スキャン (デバッグ用)
// 0x01 ～ 0x7E のアドレスを総当たりで確認し、応答があったデバイスを Serial に出力する。
// MS5611 が認識されているか確認するときに airdata_setup() 内から手動で呼ぶ。
// ----------------------------
// ★ **RELEASE では中身ごと消す。** 出力は全部 DEBUG_* なので RELEASE では
//   何も表示されないのに、126 アドレスへ I2C トランザクションを投げて結果を捨てていた。
//   起動時間の無駄であり、-Wempty-body 警告（if (!found) DEBUG_PLN(...)）の出所でもあった。
void i2c_scan() {
#ifndef RELEASE
    DEBUG_PLN(20260310, "=== I2C Scan ===");
    bool found = false;
    for (uint8_t addr = 0x01; addr < 0x7F; addr++) {
        myWire.beginTransmission(addr);
        uint8_t err = myWire.endTransmission();
        if (err == 0) {
            DEBUG_P(20260310, "Found: 0x");
            DEBUG_PNLN(20260310, addr, HEX);
            found = true;
        }
    }
    if (!found) DEBUG_PLN(20260310, "No devices found!");
    DEBUG_PLN(20260310, "================");
#endif  // !RELEASE
}

// ----------------------------
// 低レベル I2C 操作関数
// ----------------------------

// MS5611 に 1 バイトのコマンドを送信する。
// 戻り値: 成功=true、I2C エラー=false（エラーコードを Serial に出力）。
bool ms5611_write_cmd(uint8_t cmd) {
    myWire.beginTransmission(MS5611_ADDR);
    myWire.write(cmd);
    uint8_t err = myWire.endTransmission();
    if (err != 0) {
        DEBUGW_P(20260310, "I2C write error: ");
        DEBUGW_PLN(20260310, err);
        // ★ **毎ループ積まないこと。** この関数は airdata_update() の IDLE から
        //   毎ループ呼ばれる。センサーが無応答になるとログタスクが毎ループ積まれ、
        //   0.5 秒ほどでタスクキュー(40)が溢れて**以降の全タスクが捨てられる**
        //   ＝ 警報音が鳴らなくなる。気圧センサー 1 個の不調で音響警報が
        //   全停止するのは割に合わないので、ここで間引く。
        static unsigned long last_errlog_ms = 0;
        const unsigned long now_ms = millis();
        if (last_errlog_ms == 0 || now_ms - last_errlog_ms >= MS5611_ERRLOG_INTERVAL_MS) {
            last_errlog_ms = now_ms;
            enqueueTask(createLogSdfTask("MS5611 I2C write error: %d", err));
        }
        return false;
    }
    return true;
}

// PROM から指定番号（0〜6）のキャリブレーション係数を 2 バイト読み取る。
// コマンドは CMD_READ_PROM(0xA0) に (coef_num << 1) を加算して送る（データシート仕様）。
// val に読み取った 16-bit 値を格納する。戻り値: 成功=true。
bool ms5611_read_prom(uint8_t coef_num, uint16_t &val) {
    myWire.beginTransmission(MS5611_ADDR);
    myWire.write(CMD_READ_PROM + (coef_num << 1));
    uint8_t err = myWire.endTransmission();
    if (err != 0) {
        DEBUGW_P(20260310, "PROM write error: ");
        DEBUGW_PLN(20260310, err);
        enqueueTask(createLogSdfTask("MS5611 PROM write error: %d", err));
        return false;
    }

    uint8_t n = myWire.requestFrom((uint8_t)MS5611_ADDR, (uint8_t)2);
    if (n != 2) {
        DEBUGW_P(20260310, "PROM read error, got bytes: ");
        DEBUGW_PLN(20260310, n);
        enqueueTask(createLogSdfTask("MS5611 PROM read error: got %d bytes", n));
        return false;
    }
    val = (uint16_t)myWire.read() << 8;
    val |= myWire.read();
    return true;
}

// ADC 変換コマンドを送信する（変換完了の待機は含まない）。
// 非ブロッキング動作の起点。戻り値: 送信成功=true。
static bool ms5611_start_convert(uint8_t cmd) {
    return ms5611_write_cmd(cmd);
}

// 変換完了後に ADC 結果 3 バイトを読み取る。
// 必ず ms5611_start_convert() → OSR_DELAY_MS 以上待機 → この関数の順で呼ぶこと。
// val に 24-bit の生値を格納する。戻り値: 成功=true。
static bool ms5611_read_adc_result(uint32_t &val) {
    myWire.beginTransmission(MS5611_ADDR);
    myWire.write(CMD_ADC_READ);
    if (myWire.endTransmission() != 0) return false;
    uint8_t n = myWire.requestFrom((uint8_t)MS5611_ADDR, (uint8_t)3);
    if (n != 3) return false;
    val  = (uint32_t)myWire.read() << 16;
    val |= (uint32_t)myWire.read() << 8;
    val |=  myWire.read();
    return true;
}

// ADC の生値として有り得るか。
// ★ **0 は「変換していない」の印**（データシート: 変換の前に ADC Read を打つと 0 が返る）。チップが
//   黙ってリセットしたときや、変換コマンドが届いていなかったときに出る。0xFFFFFF は全ビット High で、
//   ふつうの気圧・温度では出ない。どちらも I2C の失敗として数える（2026-11-10〜）。
//   通すと気圧が負になり、pow() が NaN を返す。**起動して最初の 1 回で踏むと基準高度（ground_alt_abs）が
//   NaN で固まり、再起動するまで高度もバリオも出なかった。**
static bool ms5611_adc_plausible(uint32_t v) {
    return v != 0 && v != 0xFFFFFFu;
}

// 気圧として有り得る範囲 [hPa]。人力機の飛ぶ高さ（海面〜数百 m）より十分広く取る。
// 外れたら（NaN もここで落ちる）そのサイクルは捨てて I2C の失敗として数える。
static const float MS5611_P_MIN_HPA = 300.0f;
static const float MS5611_P_MAX_HPA = 1100.0f;

// D1・D2 の生値からキャリブレーション補正済みの気温・気圧を計算する（データシート 4.9 章）。
//
// 変数名の意味（データシートに準拠）:
//   dT   : 実測温度と基準温度の差 = D2 - C[5]*256
//   tempd: 補正前温度 (100倍値) = 2000 + dT*C[6]/2^23
//   OFF  : ゼロ点オフセット     = C[2]*2^16 + C[4]*dT/2^7
//   SENS : 感度                 = C[1]*2^15 + C[3]*dT/2^8
//
// 低温補正（Second Order Temperature Compensation）:
//   tempd < 2000（＝20.00℃未満）のとき T2/OFF2/SENS2 を追加補正する。
//   さらに tempd < -1500（＝-15.00℃未満）では追加の補正項を加える。
//
// 最終気圧: P = (D1*SENS/2^21 - OFF) / 2^15  [単位: 0.01 hPa]
static void ms5611_calculate(uint32_t D1, uint32_t D2, float &temperature, float &pressure) {
    int32_t dT    = (int32_t)D2 - (int32_t)C[5] * 256L;
    int32_t tempd = 2000 + (int64_t)dT * C[6] / 8388608LL;

    int64_t OFF  = (int64_t)C[2] * 65536LL + (int64_t)C[4] * dT / 128LL;
    int64_t SENS = (int64_t)C[1] * 32768LL + (int64_t)C[3] * dT / 256LL;

    // 低温補正（20℃未満で追加補正を実施）
    int64_t T2 = 0, OFF2 = 0, SENS2 = 0;
    if (tempd < 2000) {
        T2    = (int64_t)dT * dT / 2147483648LL;
        OFF2  = 5LL * (tempd - 2000) * (tempd - 2000) / 2;
        SENS2 = 5LL * (tempd - 2000) * (tempd - 2000) / 4;
        if (tempd < -1500) {    // -15℃未満ではさらに追加補正
            OFF2  += 7LL * (tempd + 1500) * (tempd + 1500);
            SENS2 += 11LL * (tempd + 1500) * (tempd + 1500) / 2;
        }
    }

    tempd -= T2;
    OFF   -= OFF2;
    SENS  -= SENS2;

    int32_t P = ((int64_t)D1 * SENS / 2097152LL - OFF) / 32768LL;

    temperature = tempd / 100.0f;   // 0.01℃単位 → ℃
    pressure    = P    / 100.0f;    // 0.01hPa単位 → hPa
}

// 気圧から気圧高度を計算する（国際標準大気モデル）。
// 式: altitude = 44330 * (1 - (P / P0)^(1/5.255))
//   P0=1013.25hPa（標準海面気圧）、指数 0.1902949 = 1/5.255。
// sea_level_hpa をその日の QNH に設定するとより正確な高度が得られる。
float pressure_to_altitude(float pressure_hpa, float sea_level_hpa) {
    return 44330.0f * (1.0f - pow(pressure_hpa / sea_level_hpa, 0.1902949f));
}

// GNSS補正によるグランドレベル微調整（imu_kalman_gnss_update から呼ぶ）。
// delta_m [m] だけ ground_alt_abs を動かす。正値で気圧相対高度が下がり、負値で上がる。
// グランドレベルが確定していない起動直後は無視する。
void airdata_adjust_ground_alt(float delta_m) {
    if (!ground_set) return;
    ground_alt_abs += delta_m;
}

// ----------------------------
// 初期化
// ----------------------------

// MS5611 の初期化処理。PROM から 7 つのキャリブレーション係数をすべて読み取り C[] に格納する。
// 通常はリセット後に呼ぶべきだが、現在はリセットをスキップしている（コメントより）。
// 係数の読み取りに 1 つでも失敗したら false を返す。
// MS5611 にリセットコマンドを送り、内部 PROM を再ロードさせる。
// データシート上の復帰時間は約 2.8ms。余裕を見て 10ms 待つ。
// 送り先は 0x77 なので、同じ i2c0 にいる BNO085(0x4B) には影響しない。
static bool ms5611_reset() {
    if (!ms5611_write_cmd(CMD_RESET)) return false;
    delay(10);
    return true;
}

// PROM 8 ワードの CRC4 を計算する（データシート AN520 のアルゴリズムそのまま）。
// prom[7] の下位 4bit が工場で書かれた期待値。
// 計算はシフトと XOR だけで数マイクロ秒。**係数 1 ビットの化けを黙って通さない**ための検査で、
// 全ゼロ／全 FF のような派手な壊れ方しか見ていなかった従来の検査を補う。
// 係数が 1 ビットずれると、そのフライト中ずっと気圧高度が静かにずれ続ける。
static uint8_t ms5611_crc4(uint16_t prom[8]) {
    uint16_t n_rem = 0;
    const uint16_t crc_read = prom[7];
    prom[7] = (0xFF00 & prom[7]);          // CRC の 4bit を 0 にしてから計算する
    for (int cnt = 0; cnt < 16; cnt++) {
        if (cnt & 1) n_rem ^= (uint16_t)(prom[cnt >> 1] & 0x00FF);
        else         n_rem ^= (uint16_t)(prom[cnt >> 1] >> 8);
        for (int n_bit = 8; n_bit > 0; n_bit--) {
            n_rem = (n_rem & 0x8000) ? (uint16_t)((n_rem << 1) ^ 0x3000)
                                     : (uint16_t)(n_rem << 1);
        }
    }
    prom[7] = crc_read;                    // 呼び出し側のために元へ戻す
    return (uint8_t)((n_rem >> 12) & 0x000F);
}

// 補正係数 C[0..6] を PROM から読み込む。
// 読めない、CRC が合わない、または明らかに異常な値だった場合は false。
// ★ 検査を全部通るまで C[] へは書かない。途中で失敗したときに
//   **半分だけ新しい係数**が残ると、気圧高度が静かに狂ったまま飛ぶことになる。
static bool ms5611_load_prom() {
    uint16_t prom[8];
    for (uint8_t i = 0; i <= 7; i++) {     // CRC のためワード 7 まで読む
        if (!ms5611_read_prom(i, prom[i])) {
            DEBUGW_P(20260310, "PROM read failed at C[");
            DEBUGW_P(20260310, i);
            DEBUGW_PLN(20260310, "]");
            return false;
        }
    }
    // C[1]〜C[6] が全部 0x0000 か全部 0xFFFF なら、I2C は応答しているのに
    // 中身が読めていない（バスが不安定・デバイスが未起動）。
    bool all_zero = true, all_ff = true;
    for (uint8_t i = 1; i <= 6; i++) {
        if (prom[i] != 0x0000) all_zero = false;
        if (prom[i] != 0xFFFF) all_ff   = false;
    }
    if (all_zero || all_ff) {
        DEBUGW_PLN(20260310, "MS5611 PROM looks invalid");
        enqueueTask(createLogSdTask("MS5611 PROM invalid (all 0x0000 or 0xFFFF)"));
        return false;
    }
    // CRC4 照合
    const uint8_t crc_calc = ms5611_crc4(prom);
    const uint8_t crc_want = (uint8_t)(prom[7] & 0x000F);
    if (crc_calc != crc_want) {
        DEBUGW_P(20260310, "MS5611 PROM CRC mismatch: ");
        DEBUGW_PLN(20260310, crc_calc);
        enqueueTask(createLogSdfTask("MS5611 PROM CRC NG (calc %u want %u)",
                                     (unsigned)crc_calc, (unsigned)crc_want));
        return false;
    }
    for (uint8_t i = 0; i <= 6; i++) C[i] = prom[i];
    return true;
}

bool ms5611_init() {
    // 通常はリセットを送らない。電源投入で PROM は既にロードされており、
    // 送ると 2.8ms 以上の待ちが要るだけで得が無いため。
    if (ms5611_load_prom()) return true;

    // 読めなかった場合だけ、リセットして 1 回だけやり直す。
    // ★ この関数は airdata_setup()（起動時）に加えて airdata_try_recovery()
    //   （飛行中・30 秒に 1 回）からも呼ばれる。したがって下の delay(10) は
    //   飛行中にも入り得るが、PROM 8 ワード ×2 + 10ms でも 20ms 未満に収まる。
    //   GNSS の受信バッファの余裕（GNSS_SERIAL_FIFO_SIZE、実流量で数秒）より十分内側。
    //   復旧は「アドレス応答があった」ときしか呼ばれないので、不在の機体で
    //   この待ちを毎回踏むこともない。
    // 失敗しても呼び出し側が ms5611_ok = false にして気圧なしで動作を続ける。
    DEBUGW_PLN(20260310, "MS5611 PROM read failed. retry with reset.");
    enqueueTask(createLogSdTask("MS5611 PROM read failed, retry with reset"));
    if (!ms5611_reset()) return false;
    return ms5611_load_prom();
}

// ----------------------------
// 非ブロッキング計測（ステートマシン）
// ----------------------------

// D1_raw と last_D2_raw から補正計算・高度計算・ウィンドウ処理を実行する。
// WAIT_D2 完了時に呼ばれる（D1→D2 の毎サイクル完了時）。
// valid: 気圧として有り得る値だったか（false のときは何も更新していない。呼び出し側が失敗として数える）。
static bool ms5611_process_data(bool &valid) {
    float t, p;
    ms5611_calculate(D1_raw, last_D2_raw, t, p);
    // ★ 有り得ない気圧は使わない（基準高度・last_pressure・窓のどれにも入れない。理由は上の MS5611_P_*）。
    valid = (p >= MS5611_P_MIN_HPA && p <= MS5611_P_MAX_HPA);   // NaN は比較が false なので落ちる
    if (!valid) return false;

    // ★ 無線が動いていた間に測ったサンプルか（2026-11-13〜。settings.h の BARO_RF_BLANK_ENABLED）。
    //   D1 の変換を始めてから今（D2 を読んだ）までに E220 が動いていたら捨てる。
#if BARO_RF_BLANK_ENABLED
    const bool rf = e220_rf_active_since(s_d1_start_ms);
#else
    const bool rf = false;
#endif
    float raw_alt_abs = pressure_to_altitude(p);

    // 起動時の高度をグランドレベル（0m）として記録
    // ★ 無線が動いていたサンプルでは決めない（基準が数 m ずれたまま固まる）。起動直後は無線をまだ使っていないので、ふつうは 1 回目で決まる。
    if (!ground_set) {
        if (rf) return false;
        last_temperature = t;
        last_pressure    = p;
        ground_alt_abs  = raw_alt_abs;
        ground_pressure = last_pressure;   // 起動時気圧を保存
        ground_set = true;
        enqueueTask(createLogSdfTask("Initial airdata: Temp=%.2f C, Press=%.2f hPa, Alt=%.1f m",
            last_temperature, last_pressure, raw_alt_abs));
    }
    float raw_alt = raw_alt_abs - ground_alt_abs;  // 起動地点からの相対高度 [m]

    // ★ サンプルの扱いを決める（2026-11-13〜。理由と数値は settings.h の BARO_SPIKE_REJECT_M）。
    //   ・無線が動いていた → BARO_SMP_RF
    //   ・直前の窓の平均から BARO_SPIKE_REJECT_M より離れている → BARO_SMP_SPIKE（外れ値はいつも高い側に 3〜4 m）
    //   捨てたサンプルも窓のバッファには残しておく（窓に残るものが少なすぎたら、今までどおり全部で平均する）。
    uint8_t kind = BARO_SMP_OK;
    if (rf) kind |= BARO_SMP_RF;
    if (alt_win_prev_valid && fabsf(raw_alt - alt_win_prev) > BARO_SPIKE_REJECT_M) kind |= BARO_SMP_SPIKE;
    if (kind & BARO_SMP_RF)    s_cnt_rf++;
    if (kind & BARO_SMP_SPIKE) s_cnt_spike++;
    // 気圧・気温（CSV の pressure 列・無線・表示）は使ったサンプルの値だけにする。外れ値を出さない
    if (kind == BARO_SMP_OK) { last_temperature = t; last_pressure = p; }
    s_last_raw_p = p;
    s_last_raw_t = t;
    s_last_raw_kind = kind;

    // トリム平均によるオーバーサンプリング:
    // VSPEED_WINDOW_MS 分のサンプルをバッファに蓄積し、挿入ソート後に上下 2 つずつ（約 10 サンプルの 20%。上の定義）を棄却して
    // トリム平均を求める。プロペラ干渉（~4.5Hz）による周期的外れ値を除去する。
    if (win_start == 0) win_start = millis();
    // 異常値（NaN・Inf・範囲外）はバッファに追加しない
    // D1 がゴミ値のとき pressure_to_altitude() が極端な値や NaN を返すことがある
    bool raw_alt_valid = !isnan(raw_alt) && !isinf(raw_alt) && raw_alt > -200.0f && raw_alt < 6000.0f;
    if (alt_win_count < ALT_WIN_BUF_SIZE && raw_alt_valid) {
        alt_win_buf[alt_win_count]  = raw_alt;
        alt_win_kind[alt_win_count] = kind;
        alt_win_count++;
    }
    if (millis() - win_start >= VSPEED_WINDOW_MS && alt_win_count > 0) {
        // ---- 使うサンプルを選ぶ ----
        // ふだんは BARO_SMP_OK だけ。
        float sel[ALT_WIN_BUF_SIZE];
        int n = 0, n_rf = 0;
        for (int i = 0; i < alt_win_count; i++) {
            if (alt_win_kind[i] == BARO_SMP_OK) sel[n++] = alt_win_buf[i];
            if (alt_win_kind[i] & BARO_SMP_RF) n_rf++;
        }
        // ★ **無線のせいで足りないときは、窓を閉じずに延ばす**（最大 BARO_WIN_EXTEND_MAX 窓ぶん）。
        //   10 秒に 1 回ほどの長い送信（約 350ms）は 250ms の窓をまるごと覆う。そこで「全部で平均」に落とすと、
        //   捨てたかった外れ値ごと使ってしまう（測った外れ方をまねたシミュレーションで、跳ね 0 回 → 4 回に戻った）。
        //   延ばせば送信の後のサンプルで平均できる（同じシミュレーションで跳ね 0 回・窓の間隔は最大 0.32 秒）。
        if (n < BARO_WIN_MIN_OK && n_rf > 0 && alt_win_count < ALT_WIN_BUF_SIZE &&
            millis() - win_start < (unsigned long)VSPEED_WINDOW_MS * BARO_WIN_EXTEND_MAX) {
            return false;   // 窓はまだ閉じない（last_altitude の瞬時値も動かさない）
        }
        // それでも BARO_WIN_MIN_OK より少なければ、順に広げる（どれかで足りた窓は s_cnt_fb に数える）:
        //   ①外れ値でないもの（無線の間のものも使う。AUX の Low の張り付き・延ばしても送信が終わらないとき）
        //   ②無線の間でないもの（外れ値も使う。本当の段差。次の窓からは新しい高さが基準になる）
        //   ③全部（バリオを止めない）
        if (n < BARO_WIN_MIN_OK) {
            uint8_t excl = BARO_SMP_SPIKE;     // この印の付いたサンプルを除く（① → ② → ③ の順に緩める）
            n = 0;
            for (int i = 0; i < alt_win_count; i++)
                if (!(alt_win_kind[i] & BARO_SMP_SPIKE)) sel[n++] = alt_win_buf[i];
            if (n < BARO_WIN_MIN_OK) {
                excl = BARO_SMP_RF;
                n = 0;
                for (int i = 0; i < alt_win_count; i++)
                    if (!(alt_win_kind[i] & BARO_SMP_RF)) sel[n++] = alt_win_buf[i];
            }
            if (n < BARO_WIN_MIN_OK) {
                excl = 0;
                n = 0;
                for (int i = 0; i < alt_win_count; i++) sel[n++] = alt_win_buf[i];
            }
            s_cnt_fb++;
            // 段差なら新しい値が正しい。★ ただし最後のサンプルがその段で除いたもの（たとえば①で外れ値）なら入れない
            //   （2026-11-13、BUG-78。以前は無条件に入れていて、窓の最後が外れ値だと CSV・無線・表示の気圧に外れ値が出た）。
            if (!(s_last_raw_kind & excl)) {
                last_pressure    = s_last_raw_p;
                last_temperature = s_last_raw_t;
            }
        }
        // 挿入ソート（最大32サンプルなので十分高速）
        for (int i = 1; i < n; i++) {
            float key = sel[i];
            int j = i - 1;
            while (j >= 0 && sel[j] > key) {
                sel[j + 1] = sel[j];
                j--;
            }
            sel[j + 1] = key;
        }
        // 上下を切る。★ 2026-11-13〜 捨てたぶん少ないことがあるので、数に合わせる（10 前後なら今までどおり 2 つずつ）
        int trim = (n >= 8) ? 2 : (n >= 5) ? 1 : 0;
        int lo = trim;
        int hi = n - trim;  // exclusive
        float sum = 0.0f;
        for (int i = lo; i < hi; i++) sum += sel[i];
        float avg_cur = (hi > lo) ? sum / (hi - lo) : sel[n / 2];
        // vspeed 計算。
        // ★ **窓幅ではなく実経過時間で割ること。**
        //   以前は (差分 ÷ VSPEED_WINDOW_MS) 固定だったが、これは「窓が隣り合っている」
        //   前提でしか正しくない。I2C が数秒途絶えると窓が飛び、何秒も前の高度との差を
        //   1 窓分の時間で割って**巨大な偽の昇降率**が出る（復旧直後に必ず踏む）。
        //   飛びすぎていたときは更新せず、次の窓から取り直す。
        // 1 窓目も差分を取れない（前の窓が無い）ので更新しない。
        const unsigned long win_now_ms = millis();
        const unsigned long win_dt_ms  = win_now_ms - alt_win_prev_ms;
        // ★ 上限は「無線のせいで延ばした窓の最大（VSPEED_WINDOW_MS × BARO_WIN_EXTEND_MAX）」より 1 窓ぶん長くとる
        //   （2026-11-13、BUG-83）。以前は同じ 750ms で、最大まで延ばした窓はサンプルの周期（約 24ms）のぶん必ず 750ms を
        //   越えて閉じるので V/S を更新せず、送信が続くと 2 秒で get_airdata_vspeed() が 0 に落ちていた。
        if (alt_win_prev_valid && win_dt_ms > 0 &&
            win_dt_ms <= (unsigned long)VSPEED_WINDOW_MS * (BARO_WIN_EXTEND_MAX + 1UL)) {
            last_vspeed = (avg_cur - alt_win_prev) * (1000.0f / (float)win_dt_ms);
            // ★ 実際に計算できたときだけ時刻を記録する。窓が飛んだ回に記録すると
            //   get_airdata_vspeed() の 2 秒ステイル判定が古い値を「新鮮」と誤認する。
            last_vspeed_update_ms = win_now_ms;
        }
        last_altitude     = avg_cur;
        alt_win_prev      = avg_cur;
        alt_win_prev_ms   = win_now_ms;
        alt_win_prev_valid = true;
        // 総サンプル（捨てたものも含む）÷ 窓の実際の長さ。★ 窓は無線のせいで最大 BARO_WIN_EXTEND_MAX 倍に延びるので、
        //   VSPEED_WINDOW_MS で割ると延びた窓で最大 3 倍に出る（2026-11-13、BUG-78）
        {
            const unsigned long win_len_ms = win_now_ms - win_start;
            last_win_hz = alt_win_count * 1000.0f / (float)(win_len_ms > 0 ? win_len_ms : VSPEED_WINDOW_MS);
        }
        alt_win_count     = 0;
        win_start         = win_now_ms;
        return true;   // ウィンドウ完了（VSI 再描画のトリガー）
    } else {
        // ウィンドウ未完了時は瞬時値（VARIO DETAIL の表示用。KF へは窓が閉じたときのトリム平均だけが入る）。
        // ★ 範囲外・NaN の瞬時値は入れない（窓と同じ判定）。捨てたサンプルも出さない（2026-11-13〜）。
        if (raw_alt_valid && kind == BARO_SMP_OK) last_altitude = raw_alt;
        return false;  // ウィンドウ未完了、last_vspeed 未更新
    }
}

// 気圧のサンプルを捨てた数（60 秒ログ。読むと 0 に戻す。settings.h の BARO_SPIKE_REJECT_M）
void airdata_take_reject_counts(uint32_t &spike, uint32_t &rf, uint32_t &fallback) {
    spike = s_cnt_spike; rf = s_cnt_rf; fallback = s_cnt_fb;
    s_cnt_spike = s_cnt_rf = s_cnt_fb = 0;
}

// ステートマシン方式で MS5611 の計測サイクルを進める。
// loop() から毎回呼ぶことで D1→D2 の変換を非同期に実行する。
//
// 動作フロー:
//   IDLE → D1 変換開始 → WAIT_D1 → (12ms後) D1 読取＋D2 変換開始
//        → WAIT_D2 → (12ms後) D2 読取＋計算 → IDLE（1サイクル完了、約24ms）
//
// 戻り値: 1 サイクル（気圧＋温度）が完了したとき true（約 24ms ごと）。
//         完了時に last_temperature / last_pressure / last_altitude が更新される。
// 1 回の I2C 失敗を数える。連続で MS5611_FAIL_LIMIT を超えたら通信をやめる。
// やめた後は airdata_try_recovery() が定期的に拾いに行く。
static void ms5611_note_failure() {
    ms5611_state = MS5611_IDLE;             // 途中状態を残さない
    if (++ms5611_fail_count < MS5611_FAIL_LIMIT) return;

    ms5611_ok = false;
    ms5611_fail_count = 0;
    ms5611_recovery_ms = millis();          // 直後に再試行しない
    enqueueTask(createLogSdTask("MS5611 lost (I2C). airdata disabled, will retry"));
    DEBUGW_PLN(20260917, "[MS5611] lost, disabled");
}

// 見失った MS5611 を拾い直す。MS5611_RECOVERY_INTERVAL_MS ごとに 1 回だけ試す。
// ★ まず**アドレス応答の確認 1 トランザクションだけ**を投げる。
//   不在なら数十 µs で諦めるので、Core0 を止めない。PROM 8 ワードまで読みに行くのは
//   応答があったときだけ。
static void airdata_try_recovery() {
    const unsigned long now_ms = millis();
    if (ms5611_recovery_ms != 0 &&
        now_ms - ms5611_recovery_ms < MS5611_RECOVERY_INTERVAL_MS) return;
    ms5611_recovery_ms = now_ms;

    // ★ SDA が Low に張り付いていたらバスを空けてから探す（2026-11-14）。下の応答確認（0 バイトの書き込み）は Wire が
    //   ソフトで叩くので時間切れにならず、Wire の自動の復旧（I2C0_TIMEOUT_MS の時間切れのとき）が働かない
    //   （しかも SDA が Low のままだと ACK と読み違えて「応答あり」になる）。
    if (digitalRead(I2C0_SDA_PIN) == LOW) {
        myWire.end();
        const bool cleared = i2c0_bus_clear();
        myWire.begin();
        enqueueTask(createLogSdfTask("I2C0 bus clear (SDA stuck low%s)",
                                     cleared && digitalRead(I2C0_SDA_PIN) == HIGH ? ", released" : ", STILL LOW"));
    }

    myWire.beginTransmission(MS5611_ADDR);
    if (myWire.endTransmission() != 0) return;   // まだ居ない。ログも出さない（毎回出ると溢れる）

    if (!ms5611_init()) {
        enqueueTask(createLogSdTask("MS5611 responded but PROM reload failed"));
        return;
    }

    // ★ 窓の履歴を捨てる。前の窓は何十秒も前のものなので、そのまま差分を取ると
    //   偽の昇降率になる（ms5611_process_data() の実経過時間チェックでも弾かれるが、
    //   ここで明示的に捨てておくほうが意図が読める）。
    //   ground_set は**触らない**。起動地点の基準高度は復旧後も同じでなければならない。
    alt_win_count      = 0;
    alt_win_prev_valid = false;
    win_start          = now_ms;
    ms5611_state       = MS5611_IDLE;
    ms5611_fail_count  = 0;
    // ★ バリオの KF も入れ直す（途絶えていた間に加速度だけで漂っている。BUG-118。imu_kalman_reinit のコメント）
    imu_kalman_reinit();
    ms5611_ok          = true;
    enqueueTask(createLogSdTask("MS5611 recovered"));
    DEBUGW_PLN(20260917, "[MS5611] recovered");
}

bool airdata_update() {
    if (!ms5611_ok) {           // 未接続・初期化失敗・通信途絶。定期的に拾いに行く
        airdata_try_recovery();
        return false;
    }
    switch (ms5611_state) {
        case MS5611_IDLE:
            // D1（気圧）変換を開始し、次のステートへ
            if (ms5611_start_convert(CMD_CONVERT_D1)) {
                convert_start = millis();
                s_d1_start_ms = convert_start;   // このサンプルの測定の始まり（無線が動いていたかを見る起点）
                ms5611_state  = MS5611_WAIT_D1;
            } else {
                ms5611_note_failure();
            }
            return false;

        case MS5611_WAIT_D1:
            // 変換時間が経過するまで待機
            if (millis() - convert_start < OSR_DELAY_MS) return false;
            // D1 を読み取り、続けて D2（温度）変換を開始
            if (!ms5611_read_adc_result(D1_raw) || !ms5611_adc_plausible(D1_raw)) {
                ms5611_note_failure();
                return false;
            }
            if (ms5611_start_convert(CMD_CONVERT_D2)) {
                convert_start = millis();
                ms5611_state  = MS5611_WAIT_D2;
            } else {
                ms5611_note_failure();
            }
            return false;

        case MS5611_WAIT_D2: {
            // 変換時間が経過するまで待機
            if (millis() - convert_start < OSR_DELAY_MS) return false;
            if (!ms5611_read_adc_result(last_D2_raw) || !ms5611_adc_plausible(last_D2_raw)) {
                ms5611_note_failure();
                return false;
            }
            ms5611_state = MS5611_IDLE;
            bool valid = false;
            const bool done = ms5611_process_data(valid);
            if (!valid) {                   // 有り得ない気圧（PROM が化けた等）。続けば lost → 復旧で PROM を読み直す
                ms5611_note_failure();
                return false;
            }
            ms5611_fail_count = 0;          // 1 サイクル通ったので失敗の連続は切れた
            return done;
        }
    }
    return false;
}

// MS5611 が正常に接続・初期化されているか返す
bool  get_airdata_ok()             { return ms5611_ok; }
// 最新の気圧高度 [m] を返す（起動地点からの相対高度）
float get_airdata_altitude()       { return last_altitude; }
// 最新の気圧 [hPa] を返す
// リプレイ中で CSV に pressure 列があれば、その値をそのまま返す
// ミラー中（受信モード）は受信した機体の値を返す。
// CSV は自機の値を書く必要があるので、生の実装は get_airdata_pressure_raw() に残してある。
float get_airdata_pressure() {
  if (link_mirror_active()) return link_get_pressure();
  return get_airdata_pressure_raw();
}

float get_airdata_pressure_raw() {
  if (replay_has_value(RHAVE_PRESS)) return replay_get_pressure();
  return last_pressure;
}
// 最新の気温 [℃] を返す
float get_airdata_temperature()    { return last_temperature; }
// 起動時の気圧 [hPa]（グランドレベル確定時点の計測値、"0m基準" に相当）
float get_airdata_ground_pressure(){ return ground_pressure; }
// 起動時の標準大気高度 [m]（ISA 1013.25hPa 基準。起動地点が何メートルに相当するか）
float get_airdata_ground_altitude(){ return ground_alt_abs; }
// 最新の鉛直速度 [m/s] を返す（トリム平均差分。初回ウィンドウ完了まで 0）
// I2C エラー等で 2 秒以上更新が途絶えた場合は 0 を返す（バリオ誤鳴動防止）。
// 2 秒 = VSPEED_WINDOW_MS(250ms) の 8 倍。正常時は 250ms ごとに更新されるため十分な余裕。
float get_airdata_vspeed() {
    if (last_vspeed_update_ms == 0 ||
        millis() - last_vspeed_update_ms > 2000UL) return 0.0f;
    return last_vspeed;
}
// 直前ウィンドウの総サンプルから算出した更新レート [Hz] を返す（診断用）
float get_airdata_win_hz()      { return last_win_hz; }

// ----------------------------
// setup / loop
// ----------------------------

// I2C バス（myWire）を初期化する。
// imu_setup()（BNO085）と airdata_setup()（MS5611）の両方が使うバスであるため、
// どちらよりも先に呼ぶ必要がある。GPS_TFT_map.ino の setup() 冒頭から呼ぶこと。
void airdata_wire_begin() {
    // ★ 先にバスを空けてから開く（2026-11-14）。電源が瞬断・リセットしたとき、相手が SDA を握ったままだと
    //   最初の通信から固まる。
    s_boot_bus_cleared = i2c0_bus_clear();
    myWire.begin();
    // ★ 1 回の通信の時間切れを I2C0_TIMEOUT_MS にし、切れたらバスを空けて開き直させる（2026-11-14）。既定（Stream の
    //   1000ms・復旧なし）のままだと、SDA / SCL が張り付いたとき Core0 が通信 1 回ごとに 1 秒止まっていた（地図・警報も止まる）。
    //   開き直しても i2c0 の設定（400kHz）は Wire が覚えていて戻す。
    myWire.setTimeout(I2C0_TIMEOUT_MS, true);
    // i2c0 は MS5611 だけ。400kHz で動く。
    // ★ v6 までは BNO085 と共用していて、BNO085 のクロックストレッチで
    //   RP2350 側がタイムアウト（error: 5）しバスがロックするため 100kHz に落としていた。
    //   v7 で BNO085 を SPI1（予備で i2c1）へ移してバスを分離したので、
    //   その制約は無くなった。MS5611 は 400kHz で問題なく動く。
    //   （コメントだけ 100kHz のまま残っていて、コードと正反対のことを述べていた）
    myWire.setClock(400000);
    delay(100);
}

// MS5611 の接続確認とキャリブレーション係数の読み込みを行う。
// airdata_wire_begin() と imu_setup() の後に呼ぶこと。
void airdata_setup() {
    DEBUG_PLN(20260310, "MS5611 + RP2354B Start");

    i2c_scan();

    if (s_boot_bus_cleared) enqueueTask(createLogSdTask("I2C0 bus clear at boot (SDA was stuck low)"));

    // I2C アドレスに応答があるか確認（接続チェック）
    myWire.beginTransmission(MS5611_ADDR);
    bool connected = (myWire.endTransmission() == 0);

    if (!connected) {
        DEBUGW_PLN(20260310, "MS5611 not found. Skipping.");
        enqueueTask(createLogSdTask("MS5611 not found"));
        ms5611_ok = false;
        return;
    }

    ms5611_ok = ms5611_init();
    if (!ms5611_ok) {
        DEBUGW_PLN(20260310, "MS5611 init FAILED. Continuing without airdata.");
        enqueueTask(createLogSdTask("MS5611 init FAILED"));
    } else {
        DEBUGW_PLN(20260310, "MS5611 init OK!");
        enqueueTask(createLogSdTask("MS5611 init OK"));
    }
}

