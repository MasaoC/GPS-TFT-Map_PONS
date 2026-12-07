// ============================================================
// File    : tools/destcsv_test/main.cpp
// Project : PONS v7.1 / v7.2
// Role    : src/dest_csv_rules.h（Re:PONS から destinations.csv を書き直す PONS:SETTINGS_SET,destcsv.*）のホスト単体テスト。
//           1) 行の判定（vectors.txt。Re:PONS の dest_editor.js にも同じ例を通す）
//           2) CRC32 が標準の値（Re:PONS の computeCrc32() と同じ）
//           3) 決めかけ: begin → line → end の順・内蔵と上の行と同じ名前（大文字・小文字を区別しない）・数と大きさの上限・
//              end の行数・目的地の数・CRC の照合・断ったら丸ごと捨てる・空の中身
//           --replay <file>: Re:PONS が送った命令（PONS:SETTINGS_SET,destcsv.*:...）を 1 行ずつ通し、受けた中身を出す
//           --classify <file>: 1 行ずつ判定を出す
//           （どちらも tools/repons/test/run_dest_tests.py が dest_editor.js の保存の手順・行の作り方と突き合わせる）
// Author  : MasaoC (@masao_mobile)
// Updated : 2026/12/07
// ============================================================
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "src/dest_csv_rules.h"

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, msg, ...) do { \
    if (cond) g_pass++; \
    else { g_fail++; printf("  [FAIL] line %d: " msg "\n", __LINE__, ##__VA_ARGS__); } \
} while (0)

// 本体の内蔵の目的地（src/navdata.cpp の init_destinations() の並び）
static const char* const BUILTIN[] = { "PLATHOME", "N_PILON", "S_PILON", "TAKESHIMA",
                                       "KASAOKA03", "KASAOKA21", "SHIRAHAMA34", "SHIRAHAMA16" };
static const int N_BUILTIN = 8;
static const int MAX_ENTRIES = 100 - N_BUILTIN;

static const char* kind_name(int k) {
    switch (k) {
        case DESTCSV_KIND_BLANK: return "blank";
        case DESTCSV_KIND_COMMENT: return "comment";
        case DESTCSV_KIND_ENTRY: return "entry";
        default: return "bad";
    }
}

// ---- 1) 行の判定 ----
static void test_vectors() {
    printf("[1] 行の判定（vectors.txt）\n");
    FILE* f = fopen("vectors.txt", "rb");
    CHECK(f != nullptr, "vectors.txt が開けない");
    if (!f) return;
    char buf[512];
    int n = 0;
    while (fgets(buf, sizeof(buf), f)) {
        size_t L = strlen(buf);
        while (L > 0 && (buf[L - 1] == '\n' || buf[L - 1] == '\r')) buf[--L] = '\0';
        if (L == 0 || buf[0] == '#') continue;
        char* tab = strchr(buf, '\t');
        CHECK(tab != nullptr, "TAB が無い行: %s", buf);
        if (!tab) continue;
        *tab = '\0';
        const char* want = buf;
        const char* line = tab + 1;
        char name[DESTCSV_NAME_MAX + 1];
        const int k = destcsv_classify(line, name, sizeof(name));
        CHECK(strcmp(kind_name(k), want) == 0, "「%s」: %s のはずが %s", line, want, kind_name(k));
        n++;
    }
    fclose(f);
    CHECK(n >= 40, "例が少ない（%d）", n);
    printf("  %d 例\n", n);
}

// ---- 2) CRC32 ----
static void test_crc() {
    printf("[2] CRC32\n");
    CHECK(destcsv_crc32((const uint8_t*)"123456789", 9) == 0xCBF43926u, "標準の確認値と違う");
    CHECK(destcsv_crc32((const uint8_t*)"", 0) == 0u, "空は 0");
}

static std::string crc_hex(const std::string& s) {
    char h[9];
    snprintf(h, sizeof(h), "%08X", (unsigned)destcsv_crc32((const uint8_t*)s.data(), s.size()));
    return h;
}
static std::string end_arg(int lines, int entries, const std::string& content) {
    return std::to_string(lines) + "," + std::to_string(entries) + "," + crc_hex(content);
}

// ---- 3) 決めかけ ----
static void test_stage() {
    printf("[3] 決めかけ\n");
    static DestCsvStage st;   // 8KB
    // 順に足して end で READY
    st.begin(MAX_ENTRIES);
    CHECK(st.add_line("# NAME,lat,lon", BUILTIN, N_BUILTIN) == nullptr, "注記");
    CHECK(st.add_line("KARASU30,34.637687662443454,136.54683161103168", BUILTIN, N_BUILTIN) == nullptr, "目的地");
    CHECK(st.add_line("", BUILTIN, N_BUILTIN) == nullptr, "空行");
    CHECK(st.add_line("KARASU12,34.638526733243886,136.54426302285913", BUILTIN, N_BUILTIN) == nullptr, "目的地 2");
    const std::string content = "# NAME,lat,lon\nKARASU30,34.637687662443454,136.54683161103168\n\nKARASU12,34.638526733243886,136.54426302285913\n";
    CHECK(st.len == (int)content.size() && memcmp(st.buf, content.data(), content.size()) == 0, "中身がそのまま");
    CHECK(st.lines == 4 && st.entries == 2, "行数 %d・目的地 %d", st.lines, st.entries);
    uint32_t crc = 0;
    CHECK(st.end(end_arg(4, 2, content).c_str(), &crc) && st.stage == DestCsvStage::READY, "end で READY");
    CHECK(!st.blank(), "空ではない");

    // end の照合: 行数・目的地の数・CRC・形が違えば捨てる
    const char* bad_ends[] = { "3,2,", "4,1,", "4,2,00000000", "4,2,ABC", "4,2,0123456789", "x", "" };
    for (const char* tail : bad_ends) {
        st.begin(MAX_ENTRIES);
        st.add_line("# NAME,lat,lon", BUILTIN, N_BUILTIN);
        st.add_line("KARASU30,34.637687662443454,136.54683161103168", BUILTIN, N_BUILTIN);
        st.add_line("", BUILTIN, N_BUILTIN);
        st.add_line("KARASU12,34.638526733243886,136.54426302285913", BUILTIN, N_BUILTIN);
        std::string arg = tail;
        if (arg == "3,2,") arg = end_arg(3, 2, content);
        else if (arg == "4,1,") arg = end_arg(4, 1, content);
        CHECK(!st.end(arg.c_str(), nullptr) && st.stage == DestCsvStage::NONE, "end「%s」を受けた", arg.c_str());
    }
    // CRC は大文字・小文字どちらでも
    {
        st.begin(MAX_ENTRIES);
        st.add_line("A,1,1", BUILTIN, N_BUILTIN);
        std::string h = crc_hex("A,1,1\n");
        for (auto& c : h) c = (char)tolower((unsigned char)c);
        CHECK(st.end(("1,1," + h).c_str(), nullptr), "小文字の CRC");
    }

    // 内蔵と同じ名前（大文字・小文字を区別しない）は断り、決めかけごと捨てる
    st.begin(MAX_ENTRIES);
    CHECK(st.add_line("A,1,1", BUILTIN, N_BUILTIN) == nullptr, "A");
    const char* e = st.add_line("kasaoka03,34.4,133.4", BUILTIN, N_BUILTIN);
    CHECK(e && strcmp(e, "SAME_NAME") == 0, "内蔵と同じ名前: %s", e ? e : "null");
    CHECK(st.stage == DestCsvStage::NONE && st.len == 0, "断ったら捨てる");
    e = st.add_line("B,1,1", BUILTIN, N_BUILTIN);
    CHECK(e && strcmp(e, "NOT_STARTED") == 0, "捨てたあとは NOT_STARTED: %s", e ? e : "null");
    CHECK(!st.end("0,0,00000000", nullptr), "捨てたあとの end");
    // 上の行と同じ名前
    st.begin(MAX_ENTRIES);
    st.add_line("Karasu30,34.6,136.5", BUILTIN, N_BUILTIN);
    e = st.add_line("KARASU30,34.7,136.6", BUILTIN, N_BUILTIN);
    CHECK(e && strcmp(e, "SAME_NAME") == 0, "上の行と同じ名前: %s", e ? e : "null");
    // 注記の中の名前は数えない
    st.begin(MAX_ENTRIES);
    st.add_line("#KARASU30,34.6,136.5", BUILTIN, N_BUILTIN);
    CHECK(st.add_line("KARASU30,34.6,136.5", BUILTIN, N_BUILTIN) == nullptr, "注記の名前とは重ならない");
    // 形の違う行
    st.begin(MAX_ENTRIES);
    e = st.add_line("NAME,0,0", BUILTIN, N_BUILTIN);
    CHECK(e && strcmp(e, "BAD_VALUE") == 0, "0,0: %s", e ? e : "null");
    // begin の前
    st.discard();
    e = st.add_line("A,1,1", BUILTIN, N_BUILTIN);
    CHECK(e && strcmp(e, "NOT_STARTED") == 0, "begin の前: %s", e ? e : "null");

    // 目的地の数の上限（注記・空行は数えない）
    st.begin(3);
    CHECK(st.add_line("A,1,1", BUILTIN, N_BUILTIN) == nullptr && st.add_line("B,1,1", BUILTIN, N_BUILTIN) == nullptr &&
          st.add_line("# x", BUILTIN, N_BUILTIN) == nullptr && st.add_line("C,1,1", BUILTIN, N_BUILTIN) == nullptr, "3 件まで");
    e = st.add_line("D,1,1", BUILTIN, N_BUILTIN);
    CHECK(e && strcmp(e, "FULL") == 0, "4 件目: %s", e ? e : "null");
    // 本当の上限（92 件）まで足せて、93 件目で断る
    st.begin(MAX_ENTRIES);
    bool all = true;
    for (int i = 0; i < MAX_ENTRIES; i++) {
        char l[64];
        snprintf(l, sizeof(l), "P%02d,%d.123456789012,%d.123456789012", i, 30 + i % 10, 130 + i % 10);
        all &= st.add_line(l, BUILTIN, N_BUILTIN) == nullptr;
    }
    CHECK(all && st.entries == MAX_ENTRIES, "92 件");
    e = st.add_line("P99,1,1", BUILTIN, N_BUILTIN);
    CHECK(e && strcmp(e, "FULL") == 0, "93 件目: %s", e ? e : "null");
    // 大きさの上限（注記を詰めて 8192 バイトを超える）
    st.begin(MAX_ENTRIES);
    std::string c63 = "#" + std::string(62, 'x');
    int ok_lines = 0;
    const char* last = nullptr;
    for (int i = 0; i < 200; i++) {
        last = st.add_line(c63.c_str(), BUILTIN, N_BUILTIN);
        if (last) break;
        ok_lines++;
    }
    CHECK(last && strcmp(last, "FULL") == 0 && ok_lines == DESTCSV_BUF_SIZE / 64, "大きさの上限: %d 行・%s", ok_lines, last ? last : "null");

    // 空の中身
    st.begin(MAX_ENTRIES);
    CHECK(st.blank(), "何も無い");
    st.add_line("", BUILTIN, N_BUILTIN);
    st.add_line("", BUILTIN, N_BUILTIN);
    CHECK(st.blank(), "空行だけ");
    CHECK(st.end(end_arg(2, 0, "\n\n").c_str(), nullptr) && st.blank(), "空行だけで READY");
}

// ---- --replay: Re:PONS が送った命令を通す ----
// 1 行 1 命令（PONS:SETTINGS_SET,<key>:<value>）。本体の Core0（.ino）と同じく、値が 64 バイト以上なら BAD_FORMAT。
// 返事を本体と同じ形で出し、最後に "CONTENT <16 進>" と "STAGE <READY|...>" を出す
static int replay(const char* path) {
    FILE* f = fopen(path, "rb");
    if (!f) { printf("cannot open %s\n", path); return 2; }
    static DestCsvStage st;
    char buf[1024];
    int bad = 0;
    while (fgets(buf, sizeof(buf), f)) {
        size_t L = strlen(buf);
        while (L > 0 && (buf[L - 1] == '\n' || buf[L - 1] == '\r')) buf[--L] = '\0';
        if (L == 0) continue;
        const char* P = "PONS:SETTINGS_SET,";
        if (strncmp(buf, P, strlen(P)) != 0) { printf("SKIP %s\n", buf); continue; }
        if (L >= 128) { printf("DROP (128 バイト以上の行は本体が読み捨てる)\n"); bad++; continue; }
        char* kv = buf + strlen(P);
        char* colon = strchr(kv, ':');
        if (!colon) { printf("PONS:SETTINGS_ERR,BAD_FORMAT,\n"); bad++; continue; }
        *colon = '\0';
        const char* key = kv;
        const char* val = colon + 1;
        if (strlen(val) >= 64) { printf("PONS:SETTINGS_ERR,BAD_FORMAT,\n"); bad++; continue; }
        if (strncmp(key, "destcsv.", 8) != 0) { printf("SKIP %s\n", key); continue; }
        const char* sub = key + 8;
        if (!strcmp(sub, "begin")) { st.begin(MAX_ENTRIES); printf("PONS:SETTINGS_OK,%s,%d,%d\n", key, MAX_ENTRIES, DESTCSV_LINE_MAX); }
        else if (!strcmp(sub, "discard")) { st.discard(); printf("PONS:SETTINGS_OK,%s,\n", key); }
        else if (!strcmp(sub, "line")) {
            const char* e = st.add_line(val, BUILTIN, N_BUILTIN);
            if (e) { printf("PONS:SETTINGS_ERR,%s,%s\n", e, key); bad++; }
            else printf("PONS:SETTINGS_OK,%s,%d,%s\n", key, st.lines, val);
        } else if (!strcmp(sub, "end")) {
            uint32_t crc = 0;
            if (!st.end(val, &crc)) { printf("PONS:SETTINGS_ERR,BAD_VALUE,%s\n", key); bad++; }
            else printf("PONS:SETTINGS_OK,%s,%d,%d,%08X\n", key, st.lines, st.entries, (unsigned)crc);
        } else { printf("PONS:SETTINGS_ERR,UNKNOWN_KEY,%s\n", key); bad++; }
    }
    fclose(f);
    printf("STAGE %s\n", st.stage == DestCsvStage::READY ? "READY" : st.stage == DestCsvStage::OPEN ? "OPEN" : "NONE");
    printf("CONTENT ");
    for (int i = 0; i < st.len; i++) printf("%02X", (unsigned char)st.buf[i]);
    printf("\n");
    return bad ? 1 : 0;
}

// ---- --classify: 1 行ずつ判定を出す（Re:PONS が作った行を本体の判定に通す）----
static int classify_file(const char* path) {
    FILE* f = fopen(path, "rb");
    if (!f) { printf("cannot open %s\n", path); return 2; }
    char buf[1024];
    while (fgets(buf, sizeof(buf), f)) {
        size_t L = strlen(buf);
        if (L > 0 && buf[L - 1] == '\n') buf[--L] = '\0';
        char name[DESTCSV_NAME_MAX + 1];
        printf("%s\n", kind_name(destcsv_classify(buf, name, sizeof(name))));
    }
    fclose(f);
    return 0;
}

int main(int argc, char** argv) {
    if (argc == 3 && !strcmp(argv[1], "--replay")) return replay(argv[2]);
    if (argc == 3 && !strcmp(argv[1], "--classify")) return classify_file(argv[2]);
    test_vectors();
    test_crc();
    test_stage();
    printf("PASS %d / FAIL %d\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
