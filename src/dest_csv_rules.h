// ============================================================
// File    : src/dest_csv_rules.h
// Project : PONS v7.1 / v7.2
// Role    : Re:PONS から destinations.csv を書き直すとき（mysd.cpp の serial_apply_destcsv / save_destcsv_file）の
//           「受けてよい行」の決まりと、決めかけ（begin → line × n → end）の入れ物。
//           SdFat・Serial に依存しない（tools/destcsv_test で PC 上でそのまま試す。Re:PONS の dest_editor.js と同じ例を通す）。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/12/07
// ============================================================
//
// 行の種類（docs/pons_webserial_protocol.md §4 (8)）:
//   空行 / 注記（# で始まる。制御文字は不可、UTF-8 は可）/ 目的地（"名前,緯度,経度" ちょうど 3 列）
//   目的地の名前は ASCII の表示できる文字 1〜DESTCSV_NAME_MAX 字（, を含まない・# で始まらない・前後に空白が無い）。
//   緯度・経度は 10 進（前後の空白と先頭の - は可。指数・16 進・+ は不可）で、範囲内・0,0 でない。
// ★ 起動時の読み込み（mysd.cpp の process_destinationcsv_line()）はこれより緩い（手で書いたファイルも読む）。
//   ここで受けた行は、起動時にも必ず同じ名前・同じ座標で読める（受けた行を文字のまま書くので）。
// ★ Re:PONS の判定（dest_editor.js の destRowErrors()）と合わせる。片方を変えたら tools/destcsv_test/vectors.txt に例を足して両方を通す。

#ifndef DEST_CSV_RULES_H
#define DEST_CSV_RULES_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <math.h>

#define DESTCSV_LINE_MAX 63     // 1 行のバイト数の上限（SETTINGS_SET の値 serialSetArgs.value[64] に入る長さ）
#define DESTCSV_NAME_MAX 20     // 目的地の名前の字数の上限
#define DESTCSV_BUF_SIZE 8192   // 決めかけの中身（各行の後ろに '\n'）

// 座標の形（パイロン座標の上書きと同じ判定）
static inline bool destcsv_coord_ok(double lat, double lon) {
  if (!isfinite(lat) || !isfinite(lon)) return false;
  if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return false;
  return !(lat == 0.0 && lon == 0.0);
}

// [s, e) の 10 進の数を読む（前後の空白・先頭の - は許す。指数・16 進・inf・+ は許さない）
static inline bool destcsv_parse_decimal(const char* s, const char* e, double& out) {
  while (s < e && *s == ' ') s++;
  while (e > s && e[-1] == ' ') e--;
  char tmp[32];
  const size_t n = (size_t)(e - s);
  if (n == 0 || n >= sizeof(tmp)) return false;
  int digits = 0, dots = 0;
  for (size_t i = 0; i < n; i++) {
    const char c = s[i];
    if (c >= '0' && c <= '9') digits++;
    else if (c == '.') { if (++dots > 1) return false; }
    else if (c == '-') { if (i != 0) return false; }
    else return false;
  }
  if (digits == 0) return false;
  memcpy(tmp, s, n);
  tmp[n] = '\0';
  out = strtod(tmp, nullptr);
  return isfinite(out);
}

// 目的地の 1 行（"名前,緯度,経度"）を読む。name は DESTCSV_NAME_MAX + 1 バイト以上
static inline bool destcsv_parse_entry(const char* line, char* name, size_t namesz, double& lat, double& lon) {
  const char* c1 = strchr(line, ',');
  if (!c1) return false;
  const char* c2 = strchr(c1 + 1, ',');
  if (!c2 || strchr(c2 + 1, ',')) return false;   // ちょうど 3 列
  const size_t nl = (size_t)(c1 - line);
  if (nl == 0 || nl > DESTCSV_NAME_MAX || nl >= namesz) return false;
  for (size_t i = 0; i < nl; i++) {
    const unsigned char ch = (unsigned char)line[i];
    if (ch < 0x20 || ch > 0x7E) return false;
  }
  if (line[0] == ' ' || line[0] == '#' || line[nl - 1] == ' ') return false;
  memcpy(name, line, nl);
  name[nl] = '\0';
  if (!destcsv_parse_decimal(c1 + 1, c2, lat)) return false;
  if (!destcsv_parse_decimal(c2 + 1, line + strlen(line), lon)) return false;
  return destcsv_coord_ok(lat, lon);
}

// 行の種類。DESTCSV_KIND_ENTRY のときは name に名前を入れる
enum { DESTCSV_KIND_BLANK = 0, DESTCSV_KIND_COMMENT, DESTCSV_KIND_ENTRY, DESTCSV_KIND_BAD };
static inline int destcsv_classify(const char* line, char* name, size_t namesz) {
  const size_t len = strlen(line);
  if (len > DESTCSV_LINE_MAX) return DESTCSV_KIND_BAD;
  if (len == 0) return DESTCSV_KIND_BLANK;
  if (line[0] == '#') {
    for (size_t i = 0; i < len; i++) {
      const unsigned char ch = (unsigned char)line[i];
      if ((ch < 0x20 && ch != '\t') || ch == 0x7F) return DESTCSV_KIND_BAD;   // 制御文字（UTF-8 の日本語は通す）
    }
    return DESTCSV_KIND_COMMENT;
  }
  double lat, lon;
  return destcsv_parse_entry(line, name, namesz, lat, lon) ? DESTCSV_KIND_ENTRY : DESTCSV_KIND_BAD;
}

// 標準 CRC32（IEEE 802.3。ファイル転送の PONS:DATA_END と同じ値。Re:PONS の computeCrc32()）
static inline uint32_t destcsv_crc32(const uint8_t* p, size_t n) {
  uint32_t crc = 0xFFFFFFFFu;
  while (n--) {
    crc ^= *p++;
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return crc ^ 0xFFFFFFFFu;
}

// 決めかけ（begin → line × n → end → 書く）。どれかで断ったら丸ごと捨てる（一部だけ書かれないように）
struct DestCsvStage {
  enum { NONE = 0, OPEN, READY };
  int  stage = NONE;
  char buf[DESTCSV_BUF_SIZE];
  int  len = 0, lines = 0, entries = 0;
  int  max_entries = 0;

  void discard() { stage = NONE; len = lines = entries = 0; }
  void begin(int max_ent) { discard(); max_entries = max_ent; stage = OPEN; }

  // 決めかけの中に同じ名前（大文字・小文字は区別しない）の目的地の行があるか
  bool has_name(const char* name) const {
    int p = 0;
    while (p < len) {
      const char* nl = (const char*)memchr(buf + p, '\n', (size_t)(len - p));
      const int end = nl ? (int)(nl - buf) : len;
      const int n = end - p;
      if (n > 0 && n <= DESTCSV_LINE_MAX && buf[p] != '#') {
        char line[DESTCSV_LINE_MAX + 1], other[DESTCSV_NAME_MAX + 1];
        memcpy(line, buf + p, (size_t)n);
        line[n] = '\0';
        double la, lo;
        if (destcsv_parse_entry(line, other, sizeof(other), la, lo) && strcasecmp(other, name) == 0) return true;
      }
      p = end + 1;
    }
    return false;
  }

  // 1 行足す。断るときはエラーの印（"BAD_VALUE" / "SAME_NAME" / "FULL" / "NOT_STARTED"）を返し、決めかけを捨てる。
  // builtin: 内蔵の目的地の名前（同じ名前は断る）
  const char* add_line(const char* value, const char* const* builtin, int n_builtin) {
    if (stage != OPEN) { discard(); return "NOT_STARTED"; }
    char name[DESTCSV_NAME_MAX + 1];
    const int kind = destcsv_classify(value, name, sizeof(name));
    const char* err = nullptr;
    if (kind == DESTCSV_KIND_BAD) err = "BAD_VALUE";
    else if (kind == DESTCSV_KIND_ENTRY) {
      for (int i = 0; i < n_builtin && !err; i++)
        if (builtin[i] && strcasecmp(builtin[i], name) == 0) err = "SAME_NAME";
      if (!err && has_name(name)) err = "SAME_NAME";
      if (!err && entries >= max_entries) err = "FULL";
    }
    const int vlen = (int)strlen(value);
    if (!err && len + vlen + 1 > DESTCSV_BUF_SIZE) err = "FULL";
    if (err) { discard(); return err; }
    memcpy(buf + len, value, (size_t)vlen);
    len += vlen;
    buf[len++] = '\n';
    lines++;
    if (kind == DESTCSV_KIND_ENTRY) entries++;
    return nullptr;
  }

  // 終わり。<行数>,<目的地の数>,<CRC32 の 16 進 8 桁> が中身と合えば READY。合わなければ捨てて false
  bool end(const char* value, uint32_t* crc_out) {
    unsigned l = 0, e = 0;
    char crc_s[9] = "";
    char tail = '\0';
    const bool fmt = value && sscanf(value, "%u,%u,%8[0-9A-Fa-f]%c", &l, &e, crc_s, &tail) == 3 && strlen(crc_s) == 8;
    const uint32_t crc = destcsv_crc32((const uint8_t*)buf, (size_t)len);
    const bool ok = stage == OPEN && fmt && (int)l == lines && (int)e == entries && (uint32_t)strtoul(crc_s, nullptr, 16) == crc;
    if (!ok) { discard(); return false; }
    stage = READY;
    if (crc_out) *crc_out = crc;
    return true;
  }

  // 中身が空（空行だけ）か
  bool blank() const {
    for (int i = 0; i < len; i++) if (buf[i] != '\n') return false;
    return true;
  }
};

#endif
