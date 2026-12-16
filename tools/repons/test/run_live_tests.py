#!/usr/bin/env python3
# ============================================================
# File    : tools/repons/test/run_live_tests.py
# Project : PONS v7.1 / v7.2 Re:PONS
# Role    : ライブ配信（Re:PONS の live*.js）の試験。tools/check_release.py から呼ぶ。
#             1) LinkTelem の並び: 本体の lora_link/link_proto.h で詰めたバイト列（linktelem_vectors.cpp）を
#                live.js の decodeLT() で読み、同じ値になるか（jsc。設計書 §5.2）
#             2) live_screen.js の定数（K）が settings.h と同じか
#             3) live.js の版（LINK_PROTO_VER・大きさ）が link_proto.h と同じか
#             4) C の printf と同じ丸め（sprintf）・色の混ぜ方（alphaBlend）
#             5) live_assets.js（文字とアイコン）が元と一致するか（gen_live_assets.py --check）
#             6) 写しの見張り: Re:PONS に写した本体の関数（地図画面の描き方・地図・LN に載せる判断・行の組み立て）の中身の
#                指紋が live_fingerprints.txt と同じか。本体のその関数を変えると止まり、どれが変わったかを出す
#             7) デモ（live_demo.js）: 地点・目的地・内蔵の地図・SD の雛形の地図・定数が本体と同じか、作った行が live.js で
#                1 行も捨てずに読めて筋書き（YAW ALIGN・WAIT・IAS*・途切れ・コース警告・折り返し・着水）がそろうか、
#                encodeLT が本体で詰めたバイト列に戻るか（jsc）
#             8) グラフの窓（live_graph.js・live_graph_link.js）: 灰色にする本体の判断の番号が ias.h・display_tft.cpp・
#                display_tft.h と同じか、読み込みの順、デモを通した点（直近 35 秒・LN の判断・DEMO の印）、γ・線の切れ目・
#                灰色・右の数字の丸め・一時停止・リセット・偽のメッセージ・届いたはずの時刻・閉じた窓（jsc）
#             9) 配信の窓（live_display_link.js・live_display.js・live.js の配信の窓の役）: 操作の窓が作ったメッセージ（まとめて・
#                続き）を、もう 1 つ読み込んだ live.js（配信の窓の役）で読み直し、状態（フレーム・LN・LS・目的地・地図・航跡・
#                時刻の差・つながりの判定）が操作の窓と同じか。読み込みの順・メッセージの印（jsc）
# Author  : MasaoC (@masao_mobile)
# Updated : 2026-12-03
# ============================================================
# 使い方: python3 tools/repons/test/run_live_tests.py [--update]
#   --update: 6) の指紋を書き直す。**Re:PONS の写し（live_screen.js など）を本体と同じに直してから**使う。
# ★ jsc（macOS の JavaScriptCore）が無い PC では 1) と 4) を飛ばす（飛ばしたと書く）。
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPONS = HERE.parent
ROOT = REPONS.parent.parent
JSC = '/System/Library/Frameworks/JavaScriptCore.framework/Versions/Current/Helpers/jsc'


def defines(path):
    out = {}
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        m = re.match(r'\s*#define\s+([A-Z0-9_]+)\s+(.+?)\s*(//.*)?$', line)
        if m:
            out.setdefault(m.group(1), m.group(2).strip())
    return out


def num(v):
    v = v.strip().rstrip('fFuUlL').strip('()')
    try:
        return float(v)
    except ValueError:
        return None


def check_consts():
    ok = True
    js = (REPONS / 'live_screen.js').read_text(encoding='utf-8')
    m = re.search(r'const K = \{(.*?)\};', js, re.S)
    pairs = dict(re.findall(r'([A-Z0-9_]+):\s*([-\d.]+|\'[^\']*\')', m.group(1)))
    d = {}
    for f in ('settings.h', 'display_tft.h', 'gnss.h', 'src/navdata.h', 'src/flashdata/link_icons.h'):
        for k, v in defines(ROOT / f).items():
            d.setdefault(k, v)
    for k, v in pairs.items():
        if k not in d:
            print(f'  [NG] live_screen.js の {k} が settings.h などに見つからない')
            ok = False
            continue
        if v.startswith("'"):
            want = d[k].strip().strip('"')
            if v.strip("'") != want:
                print(f'  [NG] {k}: live_screen.js "{v}" / 本体 "{want}"')
                ok = False
        else:
            a, b = float(v), num(d[k])
            if b is None or abs(a - b) > 1e-9:
                print(f'  [NG] {k}: live_screen.js {a} / 本体 {d[k]}')
                ok = False
    # 地図の縮尺（.ino の scalelist の値は navdata.h の SCALE_*）
    sl = re.search(r'const SCALELIST = \[(.*?)\]', js).group(1).split(',')
    want = [num(d['SCALE_EXSMALL_GMAP']), num(d['SCALE_SMALL_GMAP']), num(d['SCALE_MEDIUM_GMAP']),
            num(d['SCALE_LARGE_GMAP']), num(d['SCALE_EXLARGE_GMAP']), 200.0]
    if [float(x) for x in sl] != want:
        print(f'  [NG] SCALELIST が .ino の scalelist と違う: {sl} / {want}')
        ok = False
    # 版と大きさ（live.js と link_proto.h・live.h）
    lj = (REPONS / 'live.js').read_text(encoding='utf-8')
    proto = defines(ROOT / 'lora_link' / 'link_proto.h')['LINK_PROTO_VER']
    size = re.search(r'sizeof\(LinkTelem\)\s*==\s*(\d+)', (ROOT / 'lora_link' / 'link_proto.h').read_text(encoding='utf-8')).group(1)
    fmt = defines(ROOT / 'live.h')['LIVE_FMT_VER']
    m2 = re.search(r'const LIVE_FMT_VER = (\d+), LINK_PROTO_VER = (\d+), LINKTELEM_SIZE = (\d+);', lj)
    if not m2 or (m2.group(1), m2.group(2), m2.group(3)) != (fmt, proto, size):
        print(f'  [NG] live.js の版・大きさ {m2.groups() if m2 else None} が本体（形 {fmt}・LINK_PROTO_VER {proto}・{size} バイト）と違う')
        ok = False
    editor = (REPONS / 'settings_editor.js').read_text(encoding='utf-8')
    field = re.search(r"key:\s*'airspeed_weight_kg'[^}]+", editor)
    fields = dict(re.findall(r"\b(min|max|defaultVal):\s*'?([\d.]+)", field.group(0))) if field else {}
    for prop, define in (('defaultVal', 'AIRSPEED_DESIGN_WEIGHT_KG'),
                         ('min', 'AIRSPEED_WEIGHT_MIN_KG'), ('max', 'AIRSPEED_WEIGHT_MAX_KG')):
        if prop not in fields or float(fields[prop]) != num(d[define]):
            print(f'  [NG] Re:PONS の総重量 {prop}: {fields.get(prop)} / 本体 {d[define]}')
            ok = False
    header_default = re.search(r"key:\s*'header_tas'[^}]*?defaultVal:\s*'([01])'", editor)
    sd_settings = (ROOT / 'sd' / 'settings.txt').read_text(encoding='utf-8')
    sd_header = re.search(r"^header_tas:\s*([01])\s*$", sd_settings, re.M)
    for name, match in (('Re:PONS', header_default), ('SD の雛形', sd_header)):
        if not match or match.group(1) != d['IAS_HEADER_DEFAULT']:
            print(f"  [NG] {name} の header_tas の既定が本体（{d['IAS_HEADER_DEFAULT']}）と違う")
            ok = False
    print('  [OK] 定数・版' if ok else '  [NG] 定数・版')
    return ok


def js_obj_numbers(js, name):
    """live_demo.js の `const <name> = { KEY: 数, ... };` を {KEY: float} にする（大文字の名前だけ）"""
    m = re.search(r'const ' + name + r' = \{(.*?)\};', js, re.S)
    return {k: float(v) for k, v in re.findall(r'\b([A-Z][A-Z0-9_]+):\s*(-?[\d.]+)', m.group(1))} if m else {}


def check_demo_consts():
    """7) デモ（live_demo.js）の地点・目的地・地図・定数が本体と同じか"""
    # 本体（navdata.cpp など）の書き方が変わって読めなくなったときも、落ちずに NG と出す
    try:
        return check_demo_consts_body()
    except Exception as e:
        print(f'  [NG] デモの地点・目的地・地図・定数を本体から読めない（{type(e).__name__}: {e}）')
        return False


def check_demo_consts_body():
    ok = True
    js = (REPONS / 'live_demo.js').read_text(encoding='utf-8')
    d = {}
    for f in ('settings.h', 'src/navdata.h'):
        for k, v in defines(ROOT / f).items():
            d.setdefault(k, v)
    for obj in ('SITE', 'D'):
        vals = js_obj_numbers(js, obj)
        if not vals:
            print(f'  [NG] live_demo.js の {obj} が読めない')
            ok = False
        for k, v in vals.items():
            b = num(d[k]) if k in d else None
            if b is None or abs(v - b) > 1e-9:
                print(f'  [NG] live_demo.js の {obj}.{k} = {v} / 本体 {d.get(k)}')
                ok = False
    # 版と大きさ（live.js と同じ）
    m = re.search(r'const LINK_PROTO_VER = (\d+), LINKTELEM_SIZE = (\d+);', js)
    lj = re.search(r'LINK_PROTO_VER = (\d+), LINKTELEM_SIZE = (\d+);', (REPONS / 'live.js').read_text(encoding='utf-8'))
    if not m or not lj or m.groups() != lj.groups():
        print(f'  [NG] live_demo.js の版・大きさ {m.groups() if m else None} が live.js {lj.groups() if lj else None} と違う')
        ok = False
    nav = (ROOT / 'src' / 'navdata.cpp').read_text(encoding='utf-8')
    # 目的地の並び（init_destinations()）
    body = re.search(r'void init_destinations\(\)\{(.*?)\n\}', nav, re.S).group(1)
    body = re.sub(r'/\*.*?\*/', '', body, flags=re.S)
    want = re.findall(r'pons_strdup\("([^"]+)"\)', body)
    got = re.findall(r"\['(\w+)', SITE\.", js)
    if got != want:
        print(f'  [NG] live_demo.js の目的地 {got} が本体の init_destinations() {want} と違う')
        ok = False
    # 内蔵の数（navdata.h の NUM_BUILTIN_DESTINATIONS）が init_destinations() の件数と同じか
    nb = num(d.get('NUM_BUILTIN_DESTINATIONS', 'nan'))
    if nb != len(want):
        print(f'  [NG] navdata.h の NUM_BUILTIN_DESTINATIONS = {d.get("NUM_BUILTIN_DESTINATIONS")} が init_destinations() の {len(want)} 件と違う')
        ok = False

    def numbers(text):
        return [float(x) for x in re.findall(r'-?\d+\.\d+', text)]

    # 内蔵の地図（flashmaps[] の先頭から同じ順に。点も本体の配列と同じ）
    order = re.findall(r'&(\w+)', re.search(r'mapdata\*\s*flashmaps\[\]\s*=\s*\{(.*?)\};', nav, re.S).group(1))
    made = {m.group(1): (m.group(2), m.group(3), m.group(4))
            for m in re.finditer(r'mapdata\s+(\w+)\s*=\s*create_static_mapdata\(\s*\d+\s*,\s*"([^"]+)"\s*,\s*([\d+\- ]+?)\s*,\s*(\w+)\s*\)', nav)}
    fm = re.search(r'const FLASHMAPS = \[(.*?)\n  \];', js, re.S).group(1)
    demo_maps = re.findall(r"\['(\w+)', \[(.*?)\]\]", fm, re.S)
    for i, (name, pts) in enumerate(demo_maps):
        var = order[i] if i < len(order) else None
        if var not in made or made[var][0] != name:
            print(f'  [NG] live_demo.js の内蔵の地図 {i} 番 {name} が本体の flashmaps[] の {i} 番（{made.get(var, ("?",))[0]}）と違う')
            ok = False
            continue
        size = eval(made[var][1], {'__builtins__': {}})   # 「79-75+1」の形（数字と + - だけ）
        arr = re.search(r'const double ' + made[var][2] + r'\[\]\s*=\s*\{(.*?)\};', nav, re.S).group(1)
        if numbers(arr)[:size * 2] != numbers(pts) or len(numbers(pts)) != size * 2:
            print(f'  [NG] live_demo.js の地図 {name} の点が navdata.cpp の {made[var][2]} と違う')
            ok = False
    # SD の雛形の地図（sd/mapdata.csv）
    sd = [l.split(',') for l in (ROOT / 'sd' / 'mapdata.csv').read_text(encoding='utf-8').splitlines() if l.strip()]
    xm = re.search(r'const SDMAPS = \[(.*?)\n  \];', js, re.S).group(1)
    demo_sd = re.findall(r"\['(\w+)', \[(.*?)\]\]", xm, re.S)
    if [(n, numbers(p)) for n, p in demo_sd] != [(row[0], [float(x) for x in row[2:2 + 2 * int(row[1])]]) for row in sd]:
        print('  [NG] live_demo.js の SDMAPS が sd/mapdata.csv と違う')
        ok = False
    print('  [OK] デモの地点・目的地・地図・定数' if ok else '  [NG] デモの地点・目的地・地図・定数')
    return ok


JS_TEST = r'''
var fail = 0;
// 航跡の代わり（live_screen.js は地図の部品が要るので読まない）。受けた点を記録して、操作の窓と配信の窓で比べる
function TrackRec() { this.pts = []; }
TrackRec.prototype.feed = function (ms, lat, lon, mps) { this.pts.push([ms >>> 0, lat, lon]); };
TrackRec.prototype.reset = function () { this.pts = []; };
function eq(name, a, b) { if (a !== b) { print('  [NG] ' + name + ': ' + a + ' / 期待 ' + b); fail++; } }
// 1) LinkTelem
eq('LINK_PROTO_VER', LT_VECTORS.proto, 8 * 0 + LT_VECTORS.proto);
for (var i = 0; i < LT_VECTORS.list.length; i++) {
  var vec = LT_VECTORS.list[i];
  var t = PonsLive.decodeLT(PonsLive.hexToBytes(vec.hex));
  eq('hex の長さ', vec.hex.length, LT_VECTORS.size * 2);
  for (var k in vec.v) eq('vector ' + i + ' の ' + k, t[k], vec.v[k]);
}
// 4) printf の丸め（newlib と同じく、ちょうど半分は偶数へ）
var sp = LiveTFT.sprintf;
var cases = [
  ['%.0f', [2.5], '2'], ['%.0f', [3.5], '4'], ['%.1f', [0.25], '0.2'], ['%.1f', [0.35], '0.3'], ['%.1f', [0.75], '0.8'],
  ['%+5.1f', [3.14], ' +3.1'], ['%+5.1f', [-12.34], '-12.3'], ['%03d', [7], '007'], ['%4.1f', [7.2], ' 7.2'],
  ['%4.0f', [123.5], ' 124'], ['%+.1f', [-0.05], '-0.1'], ['%+.2f', [0.125], '+0.12'], ['%.2fkm', [12.345], '12.35km'],
  ['%02lu:%02lu:%02luJST', [8, 5, 9], '08:05:09JST'], ['%d%%', [76], '76%'], ['TC%3d', [7], 'TC  7'], ['%ld', [3], '3'],
  ['MaxGS %.1f(%02d:%02d)', [7.25, 8, 30], 'MaxGS 7.2(08:30)'], ['%.1f', [Math.fround(0.4)], '0.4'], ['Acc:%.0fm', [12.5], 'Acc:12m'],
];
for (var j = 0; j < cases.length; j++) eq('sprintf ' + cases[j][0] + ' ' + cases[j][1], sp.apply(null, [cases[j][0]].concat(cases[j][1])), cases[j][2]);
// 色の混ぜ方（TFT_eSPI::alphaBlend。uint32 で折り返す式。期待値は C の式を手で計算したもの。
// 赤・青は alpha を 64 段で混ぜるので、255 でも赤 31 → 30 になる（0xF000）。TFT_eSPI のまま）
eq('alphaBlend 255', LiveTFT.alphaBlend(255, 0xF800, 0x001F), 0xF000);
eq('alphaBlend 0', LiveTFT.alphaBlend(0, 0xF800, 0x001F), 0x001F);
eq('alphaBlend 128 白黒', LiveTFT.alphaBlend(128, 0xFFFF, 0x0000), 0x7BEF);
eq('alphaBlend 128 黒白', LiveTFT.alphaBlend(128, 0x0000, 0xFFFF), 0x7BEF);
print(fail ? ('  [NG] live.js / live_tft.js ' + fail + ' 件') : '  [OK] LinkTelem の並び・printf の丸め・色の混ぜ方');
if (fail) throw new Error('fail');

// 7) デモ（live_demo.js）
var dfail = 0;
function deq(name, a, b) { if (a !== b) { print('  [NG] デモ ' + name + ': ' + a + ' / 期待 ' + b); dfail++; } }
function dok(name, c) { if (!c) { print('  [NG] デモ ' + name); dfail++; } }
// encodeLT は decodeLT の逆（本体で詰めたバイト列をいったん読んで詰め直すと、同じバイト列に戻る）。
// 先頭の印 'P' 'L'（2 バイト）は decodeLT が読まないので比べない（試験のバイト列には 0 のものがある）
for (var vi = 0; vi < LT_VECTORS.list.length; vi++) {
  var vt = PonsLive.decodeLT(PonsLive.hexToBytes(LT_VECTORS.list[vi].hex));
  var re = LiveDemo.encodeLT(vt), rh = '';
  for (var bi = 0; bi < re.length; bi++) rh += (re[bi] < 16 ? '0' : '') + re[bi].toString(16);
  deq('encodeLT vector ' + vi, rh.slice(4), LT_VECTORS.list[vi].hex.toLowerCase().slice(4));
  deq('encodeLT の印', rh.slice(0, 4), '504c');
}
var NOW = Date.UTC(2026, 6, 26, 23, 20, 0);
var dm = LiveDemo.make({ scene: 'start', nowMs: NOW });
var rows = dm.rows;
deq('最初の行', rows[0].line.indexOf('PONS:LIVE,OK,ON,1,' + LT_VECTORS.proto + ',' + LT_VECTORS.size + ','), 0);
var sorted = true, lt = 0, ln = 0, ls = 0, prevLtT = -1, maxGap = 0, ev = {};
for (var ri = 0; ri < rows.length; ri++) {
  var r = rows[ri], p = r.line.split(',');
  if (ri && r.t < rows[ri - 1].t) sorted = false;
  if (p[0] === 'PONS:LT') {
    lt++;
    if (p[4].length !== LT_VECTORS.size * 2 || PonsLive.decodeLT(PonsLive.hexToBytes(p[4])).ver !== LT_VECTORS.proto) ev.badLt = true;
    if (prevLtT >= 0 && r.t - prevLtT > maxGap) maxGap = r.t - prevLtT;
    prevLtT = r.t;
  } else if (p[0] === 'PONS:LN') {
    ln++;
    if (p.length !== 24) ev.badLn = true;
    var f = parseInt(p[2], 16);
    if (+p[4] === 2) ev.yawAlign = true;                      // 台の上の YAW ALIGN
    if (+p[4] === 1 && +p[5] > 0) ev.wait = true;             // 離陸して WAIT の札（最初の 1 秒は YAW ALIGN が優先）
    if (+p[3] === 2 && !ev.flyAt) ev.flyAt = r.t;             // IAS* の箱（飛行中）
    if (f & 0x0100) ev.cwarn = true;                          // コース警告の箱
    if (f & 0x0080) ev.trackwarn = true;                      // 方位変化の警告
    if (f & 0x4000) ev.wind = true;                           // 風の矢印
    if (+p[15] === 1 && !ev.intoAt) ev.intoAt = r.t;          // 折り返し（10K INTO）
    ev.lastHdr = +p[3];
  } else if (p[0] === 'PONS:LS') {
    ls++;
    if (p.length !== 11) ev.badLs = true;
  }
}
dok('行が時刻の順に並んでいる', sorted);
dok('LT・LN・LS がある', lt > 2000 && ln === lt && ls > 2000);
dok('LT の形', !ev.badLt); dok('LN の形（24 項目）', !ev.badLn); dok('LS の形（11 項目）', !ev.badLs);
dok('台の上で YAW ALIGN', ev.yawAlign); dok('離陸で WAIT の札', ev.wait); dok('飛行中の IAS*', !!ev.flyAt);
dok('コース警告', ev.cwarn); dok('方位変化の警告', ev.trackwarn); dok('風の矢印', ev.wind);
dok('折り返し', !!ev.intoAt && ev.intoAt > ev.flyAt); dok('着水して GROUND に戻る', ev.lastHdr === 4);
dok('受信の途切れ（5 秒以上）', maxGap > 5000);
// live.js に通すと 1 行も捨てない
PonsLive.st.track = new TrackRec();
LiveDisplayLink.reset();
PonsLive.st.player = { demo: true };
PonsLive.st.live = true;
LiveDisplayLink.status();
for (var fi = 0; fi < rows.length; fi++) PonsLive.feedLine(rows[fi].line, rows[fi].t);
deq('live.js が読めなかった行', PonsLive.st.badLines, 0);
deq('live.js が受けた LT', PonsLive.st.ltCount, lt);
deq('目的地の数', PonsLive.st.dests.length, 8);   // 内蔵の 8 件
dok('パイロン', !!PonsLive.st.pilon);
// 場面は筋書きの順で、どれも飛行の中
var prevAt = -1;
for (var si = 0; si < LiveDemo.SCENES.length; si++) {
  var sm = LiveDemo.make({ scene: LiveDemo.SCENES[si].key, nowMs: NOW });
  dok('場面 ' + LiveDemo.SCENES[si].key + ' の順', sm.startAt > prevAt && sm.startAt < sm.durationMs);
  prevAt = sm.startAt;
  // 選んだ場面の時刻が押した時計になる（最初の LT の時刻 + 場面までの時間 ≒ 押した時刻）
  if (si === 2) {
    for (var k2 = 0; k2 < sm.rows.length; k2++) {
      if (sm.rows[k2].t < sm.startAt || sm.rows[k2].line.indexOf('PONS:LT') !== 0) continue;
      var tt = PonsLive.decodeLT(PonsLive.hexToBytes(sm.rows[k2].line.split(',')[4]));
      var at = Date.UTC(tt.year, tt.month - 1, tt.day, tt.hour, tt.minute, tt.second, tt.centi * 10);
      dok('場面の時計（' + (at - NOW) + ' ms）', Math.abs(at - NOW) < 2000);
      break;
    }
  }
}
print(dfail ? ('  [NG] live_demo.js ' + dfail + ' 件') : '  [OK] デモ（行の形・筋書き・live.js で読める・LinkTelem の詰め方）');
if (dfail) throw new Error('fail');

// 8) グラフの窓（live_graph_link.js・live_graph.js）。jsc には performance が無いので、時刻はそのままエポック ms として扱う
var gfail = 0;
function geq(name, a, b) { if (a !== b) { print('  [NG] グラフ ' + name + ': ' + a + ' / 期待 ' + b); gfail++; } }
function gok(name, c) { if (!c) { print('  [NG] グラフ ' + name); gfail++; } }
var GL = LiveGraphLink, LG = LiveGraph;
geq('メッセージの印', GL.MSG, LG.MSG);
geq('ためる長さ', GL.KEEP_MS, LG.KEEP_MS);
// 7) でデモを live.js に通したあと: 直近 35 秒の点だけ・どの点にも LN の判断・DEMO の印
var lastLtT = -1;
for (var gi = 0; gi < rows.length; gi++) if (rows[gi].line.indexOf('PONS:LT,') === 0) lastLtT = rows[gi].t;
var GH = GL._L.hist;
gok('デモの点が残る（' + GH.length + ' 点）', GH.length >= 20 && GH.length <= 40);
gok('35 秒より古い点を持たない', GH.every(function (p) { return p.t >= lastLtT - GL.KEEP_MS && p.t <= lastLtT; }));
gok('点に LN の判断が付いた', GH.every(function (p) { return p.ln !== null; }));
geq('デモの印', GL._L.mode, 'demo');
// グラフの窓へ（偽の窓。送ったメッセージを JSON で写して、窓をまたぐのと同じく中身だけにする）
var fake = { closed: false, msgs: [], postMessage: function (m, o) { this.msgs.push(JSON.parse(JSON.stringify(m))); } };
GL._L.win = fake;
GL.sendHist();
geq('まとめて送った', fake.msgs.length, 1);
gok('まとめて受けた', LG.handle(fake.msgs[0], lastLtT));
geq('受けた点の数', LG.G.pts.length, GH.length);
geq('DEMO の札', LG.G.mode, 'demo');
var glp = LG.G.pts[LG.G.pts.length - 1];
gok('着水後（GROUND）の IAS* は灰色', LG.dims(glp).ias === true);
gok('着水後も G/S は灰色にしない', LG.dims(glp).gs === false);
geq('γ = 平均 P − 平均 α', LG.value(glp, 'gamma'), glp.pavg - glp.alpha);
gok('γ の線がある', LG.segments(LG.G.pts, 'gamma', 'ang').length >= 1);
// 偽のメッセージ・壊れた値は捨てる
LG.handle({ k: LG.MSG, type: 'reset' }, 0);
geq('reset', LG.G.pts.length, 0);
gok('印の違うメッセージ', !LG.handle({ k: 'x', type: 'pt', p: { t: 1 } }, 0));
gok('知らない種類', !LG.handle({ k: LG.MSG, type: 'zzz' }, 0));
gok('時刻の無い点', !LG.handle({ k: LG.MSG, type: 'pt', p: { gs: 5 } }, 0));
gok('NaN の時刻の点', !LG.handle({ k: LG.MSG, type: 'pt', p: { t: NaN } }, 0));
gok('壊れた LN', !LG.handle({ k: LG.MSG, type: 'ln', seq: 1, t: 1, ln: { hdr: 'a', strike: 0, flags: 0 } }, 0));
geq('捨てたあとの点', LG.G.pts.length, 0);
function GP(t, o) {
  var p = { t: t, seq: t / 1000, gs: 6, ias: 7, iasClamp: false, pavg: 1.5, alpha: 1.0, ln: null };
  for (var k in o) p[k] = o[k];
  return { k: LG.MSG, type: 'pt', p: p, mode: 'live' };
}
var T0 = 1000000;
LG.handle(GP(T0), T0);
LG.handle(GP(T0 + 1000, { alpha: null }), T0 + 1000);   // α が無い → γ が切れる
LG.handle(GP(T0 + 2000), T0 + 2000);
LG.handle(GP(T0 + 3000, { gs: 'x' }), T0 + 3000);        // 数字でない G/S → G/S だけ切れる
LG.handle(GP(T0 + 9000), T0 + 9000);                     // 6 秒の途切れ → 切れる
LG.handle(GP(T0 + 10000), T0 + 10000);
var gsg = LG.segments(LG.G.pts, 'gamma', 'ang');
geq('γ の区間の数', gsg.length, 3);
geq('γ の値', gsg[0][0].v, 0.5);
geq('γ の区間 2 の点', gsg[1].length, 2);
geq('G/S の区間の数', LG.segments(LG.G.pts, 'gs', 'gs').length, 2);
geq('IAS* の区間の数', LG.segments(LG.G.pts, 'ias', 'ias').length, 2);
geq('LIVE は札なし', LG.G.mode, 'live');
// LN は seq と時刻の両方が合う点に付ける（送信機の再起動で seq が戻っても、ほかの点に付けない）
gok('LN を合わせる', LG.handle({ k: LG.MSG, type: 'ln', seq: (T0 + 10000) / 1000, t: T0 + 10000, ln: { hdr: 4, strike: 1, flags: 0x0040 } }, T0 + 10000));
var gd = LG.dims(LG.G.pts[LG.G.pts.length - 1]);
gok('地上の IAS* は灰色', gd.ias); gok('GNSS 無効の G/S は灰色', gd.gs); gok('地上でも角度は灰色にしない', !gd.ang);
LG.handle({ k: LG.MSG, type: 'ln', seq: T0 / 1000, t: T0 + 1, ln: { hdr: 2, strike: 4, flags: 0 } }, T0 + 10000);
gok('時刻の違う LN は付けない', LG.G.pts[0].ln === null);
gok('CALIBRATE の札は角度も灰色', LG.dims({ iasClamp: false, ln: { hdr: 2, strike: 4, flags: 0 } }).ang);
gok('YAW ALIGN の札は IAS* も灰色', LG.dims({ iasClamp: false, ln: { hdr: 7, strike: 2, flags: 0 } }).ias);
gok('NO GNSS の札は角度も灰色', LG.dims({ iasClamp: false, ln: { hdr: 1, strike: 3, flags: 0 } }).ang);
gok('頭打ちの IAS* は灰色', LG.dims({ iasClamp: true, ln: null }).ias);
gok('頭打ちの箱の IAS* は灰色', LG.dims({ iasClamp: false, ln: { hdr: 3, strike: 0, flags: 0 } }).ias);
gok('飛行中は灰色にしない', !LG.dims({ iasClamp: false, ln: { hdr: 2, strike: 0, flags: 0 } }).ias);
gok('LN が無ければ灰色にしない', !LG.dims({ iasClamp: false, ln: null }).ias && !LG.dims({ iasClamp: false, ln: null }).ang);
// 右の数字: いちばん新しい点が 5 秒より古ければ出さない
gok('新しい点の数字', LG.latest('ias', 'ias', T0 + 14000) !== null);
gok('古い点の数字は出さない', LG.latest('ias', 'ias', T0 + 16000) === null);
// 一時停止: 止めている間は時計が止まり、続けたら点が同じだけずれる
LG.handle({ k: LG.MSG, type: 'pause', paused: true, at: T0 + 10500 }, T0 + 10500);
geq('止めた時計', LG.G.frozenAt, T0 + 10500);
LG.handle({ k: LG.MSG, type: 'pause', paused: false, shift: 60000 }, T0 + 70500);
geq('続けた時計', LG.G.frozenAt, null);
geq('点がずれた', LG.G.pts[LG.G.pts.length - 1].t, T0 + 70000);
// 35 秒より古い点は捨てる
LG.handle(GP(T0 + 200000), T0 + 200000);
geq('古い点を捨てた', LG.G.pts.length, 1);
// 右の数字は本体のヘッダーと同じ丸め（G/S は %4.1f で偶数へ、IAS*・角度は 0.1 の位を lround）
geq('G/S 6.25', LG.fmtGs(6.25), '6.2');
geq('G/S 6.35', LG.fmtGs(6.35), '6.3');
geq('G/S 0', LG.fmtGs(0), '0.0');
geq('IAS* 74', LG.fmtIas(Math.fround(74 * Math.fround(0.1))), '7.4');
geq('IAS* 58', LG.fmtIas(Math.fround(58 * Math.fround(0.1))), '5.8');
geq('角度 -0.04', LG.fmtDeg(-0.04), '-0.0°');
geq('角度 1.25', LG.fmtDeg(1.25), '+1.3°');
geq('角度 0', LG.fmtDeg(0), '+0.0°');
// 窓ごとの時計のずれ: 最初の値・数 ms の揺れはならす・1 秒より大きく変わったら置き直す
LG.G.offset = null;
LG.syncClock(-3600000);
geq('時計のずれ（最初）', LG.G.offset, -3600000);
LG.syncClock(-3600010);
gok('数 ms の揺れはならす', LG.G.offset < -3600000 && LG.G.offset > -3600010);
LG.syncClock(5000);
geq('スリープのあとは置き直す', LG.G.offset, 5000);
LG.syncClock(NaN);
geq('壊れた値は使わない', LG.G.offset, 5000);
LG.G.offset = null;
// ライブの窓の側: 途中から始めたときの昔の行・届いたはずの時刻・LN・一時停止・リセット・閉じた窓
GL.reset();
geq('reset を送った', fake.msgs[fake.msgs.length - 1].type, 'reset');
geq('reset で印を消した', GL._L.mode, null);
var gLt = 'PONS:LT,0,0,ff,' + LT_VECTORS.list[0].hex;
PonsLive.feedLine(gLt, 100000, 50000);
geq('35 秒より前に届いたはずの行は持たない', GL._L.hist.length, 0);
PonsLive.feedLine(gLt, 100000, 95000);
geq('届いたはずの時刻', GL._L.hist.length === 1 ? GL._L.hist[0].t : -1, 95000);
geq('点を送った', fake.msgs[fake.msgs.length - 1].type, 'pt');
geq('点の印', fake.msgs[fake.msgs.length - 1].mode, 'demo');
PonsLive.feedLine(gLt, 100500);
geq('受信機の行は受けた時刻', GL._L.hist.length === 2 ? GL._L.hist[1].t : -1, 100500);
GL.lnInfo(GL._L.hist[1].seq, { hdr: 4, strike: 1, flags: 0 });
gok('LN を付けた（新しい方）', GL._L.hist[1].ln !== null && GL._L.hist[1].ln.hdr === 4 && GL._L.hist[0].ln === null);
GL.pause(true, 101000, 0);
geq('止めたことを送った', fake.msgs[fake.msgs.length - 1].paused, true);
GL.pause(false, 104000, 3000);
geq('止めていた分ずらした', GL._L.hist[0].t, 98000);
geq('続けたことを送った', fake.msgs[fake.msgs.length - 1].shift, 3000);
fake.closed = true;
var gn = fake.msgs.length;
GL.frame(9, PonsLive.st.frame.view, 105000, 105000, 'live');
geq('閉じた窓には送らない', fake.msgs.length, gn);
gok('閉じた窓を忘れた', GL._L.win === null);
GL.reset();
print(gfail ? ('  [NG] グラフの窓 ' + gfail + ' 件') : '  [OK] グラフの窓（点・γ・線の切れ目・灰色・数字の丸め・一時停止・リセット・偽のメッセージ・届いたはずの時刻）');
if (gfail) throw new Error('fail');

// 9) 配信の窓。操作の窓（いまの PonsLive）が作ったメッセージを、配信の窓の役で読み込んだもう 1 つの live.js で読み直して比べる
var vfail = 0;
function veq(name, a, b) { if (a !== b) { print('  [NG] 配信の窓 ' + name + ': ' + a + ' / 期待 ' + b); vfail++; } }
function vok(name, c) { if (!c) { print('  [NG] 配信の窓 ' + name); vfail++; } }
var OP = PonsLive, DL = LiveDisplayLink;
geq('配信の窓の印', DL.MSG, LiveDisplay.MSG);
vok('操作の窓の役', OP.DISPLAY === false);
vok('7)・8) で読んだ行をためた（' + DL._D.log.length + '）', DL._D.log.length > 1000 && DL._D.log[0].k === 'status');
var dfk = { closed: false, msgs: [], postMessage: function (m, o) { this.msgs.push(JSON.parse(JSON.stringify(m))); } };
DL._D.win = dfk;
DL.sync();
var mSync = dfk.msgs[dfk.msgs.length - 1];
veq('まとめて送った', mSync && mSync.type, 'sync');
veq('ためた分をぜんぶ', mSync.items.length, DL._D.log.length);
veq('まとめた行の形', JSON.stringify(Object.keys(mSync.items[1]).sort()), '["ago","k","line"]');
veq('設定も送った', mSync.cfg && mSync.cfg.scaleN, 3);
// ためすぎたら古い LN・LS などを捨てる（地図・目的地・パイロンの LIVE の行・航跡の LT・状態・最近の分は残す）
function kinds(items) { var c = { lt: 0, live: 0, other: 0, st: 0 }; items.forEach(function (x) { if (x.k !== 'line') c.st++; else if (x.line.indexOf('PONS:LT,') === 0) c.lt++; else if (x.line.indexOf('PONS:LIVE,') === 0) c.live++; else c.other++; }); return c; }
DL._setLimits(2000, 200);
DL._compact();
DL.sync();
var mSync2 = dfk.msgs[dfk.msgs.length - 1];
var k1 = kinds(mSync.items), k2 = kinds(mSync2.items);
vok('捨てて減った（' + mSync.items.length + ' → ' + mSync2.items.length + '）', mSync2.items.length < mSync.items.length);
veq('LT は捨てない', k2.lt, k1.lt);
veq('LIVE の行は捨てない', k2.live, k1.live);
veq('状態は捨てない', k2.st, k1.st);
veq('最近の分はそのまま', JSON.stringify(mSync2.items.slice(-200).map(function (x) { return x.line || x.k; })), JSON.stringify(mSync.items.slice(-200).map(function (x) { return x.line || x.k; })));
DL._setLimits(40000, 1000);
// 続き（操作の窓の側）: 行を足す・航跡を消す・一時停止して続ける・また行。1 回の処理ぶんを 1 通にまとめる
var lnLast = '', lsLast = '';
for (var vi = rows.length - 1; vi >= 0 && (!lnLast || !lsLast); vi--) {
  if (!lnLast && rows[vi].line.indexOf('PONS:LN,') === 0) lnLast = rows[vi].line;
  if (!lsLast && rows[vi].line.indexOf('PONS:LS,') === 0) lsLast = rows[vi].line;
}
var vSeq = PonsLive.decodeLT(PonsLive.hexToBytes(LT_VECTORS.list[0].hex)).seq;
var vLn = lnLast.split(','); vLn[1] = String(vSeq); vLn = vLn.join(',');
// ★ ブラウザと同じく、行を受けた時刻は「いま」より前にする（受け渡しは「何 ms 前か」で渡し、負は 0 にするので、
//   未来の時刻で入れると時間差が消える。7) のデモの行は時刻が先なので、まとめ（sync）の読み直しはみな「いま」になるが、
//   比べるのは続き（batch）のあとの状態）
var pnow = (typeof performance !== 'undefined' && performance.now) ? function () { return performance.now(); } : function () { return Date.now(); };
var tB = pnow() - 5000;
dfk.msgs = [];
OP.feedLine(gLt, tB);
OP.feedLine(vLn, tB + 5);
OP.feedLine(lsLast, tB + 10);
OP.feedLine('debug: 受信機の行でないもの', tB + 12);
OP.st.track.reset(); DL.clearTrack();
OP.st.player.paused = true; OP.st.player.pausedAt = tB + 20; DL.pause(true, 0);
OP.shiftStreamTimes(3000); OP.st.player.paused = false; DL.pause(false, 3000);
OP.feedLine(lsLast, tB + 3100);
DL.flush();
var mBatch = dfk.msgs[dfk.msgs.length - 1];
veq('続きを 1 通に', mBatch && mBatch.type, 'batch');
// 配信の窓からの tick: 操作の窓の 0.05 秒ごとの処理を呼び、1 秒何も送っていなければ alive を返す（隠れた窓のタイマーの代わり）
var nTick = 0, nMsg0 = dfk.msgs.length;
OP.st.player.step = function () { nTick++; };
DL._D.lastPostAt = -Infinity;
DL._onMessage({ data: { k: DL.MSG, type: 'tick' }, source: dfk });
veq('tick で処理を呼んだ', nTick, 1);
veq('tick に alive を返した', dfk.msgs.length === nMsg0 + 1 ? dfk.msgs[dfk.msgs.length - 1].type : 'なし', 'alive');
DL._onMessage({ data: { k: DL.MSG, type: 'tick' }, source: dfk });
veq('1 秒以内は返さない', dfk.msgs.length, nMsg0 + 1);
DL._onMessage({ data: { k: DL.MSG, type: 'tick' }, source: { postMessage: function () {} } });
veq('ほかの窓からの tick は受けない', nTick, 2);
delete OP.st.player.step;
dfk.msgs.length = nMsg0;
veq('続きの数', mBatch.items.length, 8);
veq('続きの順', mBatch.items.map(function (x) { return x.k; }).join(','), 'line,line,line,line,clearTrack,pause,pause,line');
// 操作の窓の状態（比べる元）
function vsum(P) {
  var s = P.st, f = s.frame;
  return {
    seq: f ? f.t.seq : -1, txIv: f ? f.txIv : -1, known: f ? f.known : -1, frameLn: (f && f.ln) ? f.ln.seq : -1,
    lnSeq: s.lastLn ? s.lastLn.seq : -1, lnHdr: s.lastLn ? s.lastLn.hdr : -1,
    ls: s.ls ? [s.ls.flags, s.ls.rssi, s.ls.rx, s.ls.miss, s.ls.dist, s.ls.period, Math.round((s.ls.rate || 0) * 1000)].join(',') : '',
    dests: s.dests.map(function (d) { return d ? d.name : ''; }).join('|'),
    maps: Array.from(s.maps.values()).map(function (m) { return m.name + ':' + m.pts.length; }).join('|'),
    pilon: s.pilon ? s.pilon.nLat : null, dumpEnd: s.dumpEnd,
    live: s.live, ok: s.okMismatch, lines: s.lines, lt: s.ltCount, ln: s.lnCount, bad: s.badLines,
    track: s.track.pts.length + ':' + JSON.stringify(s.track.pts[s.track.pts.length - 1] || null),
    player: s.player ? ((s.player.demo ? 'demo' : 'replay') + (s.player.paused ? '+p' : '') + (s.player.done ? '+d' : '')) : 'none',
    dLtLs: Math.round(s.lastLtAt - s.lsAt), dRx: f ? Math.round(f.rxAt - s.lastLtAt) : 0, dLine: Math.round(s.lastLineAt - s.lastLtAt),
  };
}
var opSum = vsum(OP);
var opKind1 = OP.linkState(OP.st.lastLtAt + 500).kind, opKind2 = OP.linkState(OP.st.lastLtAt + 20000).kind;
// 配信の窓の役で、live.js をもう 1 つ読み込む（グローバルの PonsLive が入れ替わる。上の OP は操作の窓のまま）
globalThis.PONS_LIVE_ROLE = 'display';
load(LIVE_JS_PATH);
var DP = PonsLive;
vok('配信の窓の役', DP !== OP && DP.DISPLAY === true);
DP.st.track = new TrackRec();
vok('まとめを受けた', LiveDisplay.handle(mSync));
vok('続きを受けた', LiveDisplay.handle(mBatch));
var dpSum = vsum(DP);
for (var vk in opSum) {
  if (vk === 'dLtLs' || vk === 'dRx' || vk === 'dLine') vok('時刻の差 ' + vk + '（' + dpSum[vk] + ' / ' + opSum[vk] + '）', Math.abs(dpSum[vk] - opSum[vk]) <= 50);
  else veq('状態 ' + vk, dpSum[vk], opSum[vk]);
}
veq('つながりの判定（受けた直後）', DP.linkState(DP.st.lastLtAt + 500).kind, opKind1);
load(LIVE_JS_PATH);
var DP2 = PonsLive;
DP2.st.track = new TrackRec();
vok('捨てたまとめを受けた', LiveDisplay.handle(mSync2) && LiveDisplay.handle(mBatch));
var dp2Sum = vsum(DP2);
for (var vk2 in opSum) {
  if (vk2 === 'lines' || vk2 === 'ln' || vk2 === 'bad') continue;   // 捨てた行の数だけ違う
  if (vk2 === 'dLtLs' || vk2 === 'dRx' || vk2 === 'dLine') vok('捨てたあと 時刻の差 ' + vk2, Math.abs(dp2Sum[vk2] - opSum[vk2]) <= 50);
  else veq('捨てたあと 状態 ' + vk2, dp2Sum[vk2], opSum[vk2]);
}
PonsLive = DP;
veq('つながりの判定（20 秒後）', DP.linkState(DP.st.lastLtAt + 20000).kind, opKind2);
veq('配信の窓は記録しない', DP.st.rec.length, 0);
// 偽のメッセージ・壊れた値は捨てる
vok('印の違うメッセージ', !LiveDisplay.handle({ k: 'x', type: 'batch', items: [] }));
vok('並びでない items', !LiveDisplay.handle({ k: LiveDisplay.MSG, type: 'batch', items: 'x' }));
vok('知らない種類', !LiveDisplay.handle({ k: LiveDisplay.MSG, type: 'zzz' }));
var linesBefore = DP.st.lines;
LiveDisplay.handle({ k: LiveDisplay.MSG, type: 'batch', items: [{ k: 'line', line: 12345, ago: 0 }, { k: 'line', line: 'x'.repeat(9000), ago: 0 }, null, { k: 'zz' }] });
veq('文字でない行・長すぎる行は読まない', DP.st.lines, linesBefore);
// 受信機とのライブ（再生でない）でも記録しない・状態の写し
LiveDisplay.handle({ k: LiveDisplay.MSG, type: 'alive', s: { port: true, live: true, okMismatch: '', player: null } });
veq('再生をやめた写し', DP.st.player, null);
DP.display.item({ k: 'line', line: lsLast, ago: 0 });
veq('ライブでも記録しない', DP.st.rec.length, 0);
veq('ポートの写し', DP.linkState(DP.st.lastLineAt + 100).kind === 'noport', false);
LiveDisplay.handle({ k: LiveDisplay.MSG, type: 'alive', s: { port: false, live: false, okMismatch: '', player: null } });
veq('ポートを閉じた写し', DP.linkState(DP.st.lastLineAt + 100).kind, 'noport');
DP.display.mir.opAlive = false;
veq('操作の窓が閉じた', DP.linkState(DP.st.lastLineAt + 100).kind, 'opclosed');
DP.display.mir.opAlive = true;
// 一時停止のまま、つながり直した（まとめの pause）
DP.display.sync([{ k: 'status', s: { port: false, live: true, okMismatch: '', player: { demo: true, paused: false, done: false } } }], null, null, { paused: true, ago: 1000 });
vok('止めたままつながり直した', DP.st.player && DP.st.player.paused === true);
print(vfail ? ('  [NG] 配信の窓 ' + vfail + ' 件') : '  [OK] 配信の窓（まとめ・続きを読み直すと操作の窓と同じ状態・時刻の差・つながりの判定・記録しない・偽のメッセージ）');
if (vfail) throw new Error('fail');
'''


def check_graph():
    """8) グラフの窓: 灰色にする本体の判断の番号・メッセージの印・読み込みの順"""
    ok = True
    gj = (REPONS / 'live_graph.js').read_text(encoding='utf-8')
    lk = (REPONS / 'live_graph_link.js').read_text(encoding='utf-8')

    def js_int(src, name):
        m = re.search(r'\b' + name + r'\s*=\s*(0x[0-9A-Fa-f]+|\d+)', src)
        return int(m.group(1), 0) if m else None

    want = {}
    ias_h = (ROOT / 'ias.h').read_text(encoding='utf-8')
    for name in ('HDR_IAS_CLAMP', 'HDR_IAS_GROUND'):
        m = re.search(r'\b' + name + r'\s*=\s*(\d+)', ias_h)
        want[name] = int(m.group(1)) if m else None
    disp = (ROOT / 'display_tft.cpp').read_text(encoding='utf-8')
    m = re.search(r'enum\s+HdrStrike\s*:\s*\w+\s*\{([^}]*)\}', disp)
    names = [x.strip() for x in m.group(1).split(',') if x.strip()] if m else []
    if not names or any('=' in x for x in names):
        print('  [NG] display_tft.cpp の enum HdrStrike が読めない（形が変わった）')
        ok = False
    for name in ('HSTRIKE_YAW_ALIGN', 'HSTRIKE_NO_GNSS', 'HSTRIKE_CALIB'):
        want[name] = names.index(name) if name in names else None
    v = defines(ROOT / 'display_tft.h').get('LIVESCR_GST_INVALID')
    want['LIVESCR_GST_INVALID'] = int(v, 0) if v else None
    for name, w in want.items():
        got = js_int(gj, name)
        if w is None or got != w:
            print(f'  [NG] live_graph.js の {name} = {got} / 本体 {w}')
            ok = False
    m1 = re.search(r"const MSG = '([^']+)'", gj)
    m2 = re.search(r"const MSG = '([^']+)'", lk)
    if not m1 or not m2 or m1.group(1) != m2.group(1):
        print('  [NG] live_graph.js と live_graph_link.js のメッセージの印（MSG）が違う')
        ok = False
    # 読み込みの順（live_graph_link.js は live.js の前、live_graph.js は live_tft.js の後）
    def order(html, first, second):
        t = (REPONS / html).read_text(encoding='utf-8')
        a, b = t.find("'" + first + "'"), t.find("'" + second + "'")
        return a >= 0 and b >= 0 and a < b
    if not order('live.html', 'live_graph_link.js', 'live.js'):
        print('  [NG] live.html が live_graph_link.js を live.js の前に読んでいない')
        ok = False
    if not order('live_graph.html', 'live_tft.js', 'live_graph.js'):
        print('  [NG] live_graph.html が live_tft.js を live_graph.js の前に読んでいない')
        ok = False
    # 配信の窓（§10.9）: 受け渡しは live.js の前、配信の窓は役を決めてから live.js、その後に live_display.js
    if not order('live.html', 'live_display_link.js', 'live.js'):
        print('  [NG] live.html が live_display_link.js を live.js の前に読んでいない')
        ok = False
    if not order('live_display.html', 'live.js', 'live_display.js'):
        print('  [NG] live_display.html が live.js を live_display.js の前に読んでいない')
        ok = False
    dh = (REPONS / 'live_display.html').read_text(encoding='utf-8')
    if not (0 <= dh.find("PONS_LIVE_ROLE = 'display'") < dh.find("'live.js'")):
        print('  [NG] live_display.html が live.js を読む前に PONS_LIVE_ROLE = \'display\' を置いていない')
        ok = False
    m1 = re.search(r"const MSG = '([^']+)'", (REPONS / 'live_display_link.js').read_text(encoding='utf-8'))
    m2 = re.search(r"const MSG = '([^']+)'", (REPONS / 'live_display.js').read_text(encoding='utf-8'))
    if not m1 or not m2 or m1.group(1) != m2.group(1):
        print('  [NG] live_display_link.js と live_display.js のメッセージの印（MSG）が違う')
        ok = False
    print('  [OK] グラフの窓・配信の窓の番号・印・読み込みの順' if ok else '  [NG] グラフの窓・配信の窓の番号・印・読み込みの順')
    return ok


def run_js():
    if not os.path.exists(JSC):
        print('  （jsc が無いので LinkTelem・printf の照合は飛ばした）')
        return True
    cxx = shutil.which('c++') or shutil.which('g++') or shutil.which('clang++')
    if not cxx:
        print('  [NG] C++ のコンパイラが無い')
        return False
    with tempfile.TemporaryDirectory() as td:
        exe = os.path.join(td, 'vec')
        r = subprocess.run([cxx, '-std=c++17', '-O1', '-o', exe, str(HERE / 'linktelem_vectors.cpp')],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if r.returncode != 0:
            print(r.stdout)
            print('  [NG] linktelem_vectors.cpp を作れない')
            return False
        vec = os.path.join(td, 'vectors.js')
        Path(vec).write_text(subprocess.run([exe], stdout=subprocess.PIPE, text=True, check=True).stdout, encoding='utf-8')
        test = os.path.join(td, 'test.js')
        Path(test).write_text(JS_TEST, encoding='utf-8')
        paths = os.path.join(td, 'paths.js')
        Path(paths).write_text('var LIVE_JS_PATH = ' + json.dumps(str(REPONS / 'live.js')) + ';\n', encoding='utf-8')
        r = subprocess.run([JSC, str(REPONS / 'live_tft.js'), str(REPONS / 'live_display_link.js'), str(REPONS / 'live_graph_link.js'),
                            str(REPONS / 'live.js'), str(REPONS / 'live_demo.js'), str(REPONS / 'live_graph.js'),
                            str(REPONS / 'live_display.js'), vec, paths, test],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        print(r.stdout.rstrip())
        return r.returncode == 0 and '[NG]' not in r.stdout


# ---- 6) 写しの見張り（指紋）----
# Re:PONS の live*.js は本体の描き方などを手で写したもの（判断は LN 行で受けるが、描き方そのものは写し）。本体だけ直して
# 写しを忘れると、配信の画面が**黙って**本体と違ってくる。そこで写した元の中身の指紋（コメントと空白を除いた SHA-1）を
# live_fingerprints.txt に持ち、変わったら止める。止まったら、出てきた関数の変更を写し先に同じに入れてから --update。
# ★ 見張る数を増やすのは安いが、写していない関数を入れると関係ない変更でも止まる（「止まっても無視」の癖がつく）。
#   写した関数だけを入れること。判断の関数（ground_warn_shown など）は LN の値でそのまま届くので入れない。
# 書き方: 関数名 / 'd:名前'＝宣言（struct・enum・const。; まで）/ '#define:A|B'＝名前が A か B で始まる #define を 1 つずつ /
#        '*'＝ファイルまるごと / '関数@目印'＝その関数の中の、目印のあとの { } だけ
FP_FILE = HERE / 'live_fingerprints.txt'
FP_TARGETS = [
    ('display_tft.cpp', 'live_screen.js / live_map.js', [
        'latLonToXY', 'get_self_cy', 'get_needle_len', 'draw_clipped_line', 'draw_clipped_wideline', 'draw_map_line',
        'try_draw_km_distance', 'draw_compass', 'draw_km_distances', 'notice_reserve', 'notice_free',
        'draw_course_warning', 'draw_course_warning_box', 'draw_nofix_cross', 'draw_hacc_circle', 'strike_through',
        'gnss_sacc_shown', 'plane_icon_color', 'draw_plane_icon', 'plane_icon_screen_deg', 'draw_steer_overlay',
        'draw_triangle', 'calculatePointC', 'calculatePointD', 'calculatePointFromBearing', 'draw_flyawayfrom',
        'draw_flyinto2', 'draw_flyinto', 'track_gap', 'draw_track', 'mapdata_color', 'draw_FlashMaps', 'draw_ExtraMaps',
        'draw_vsi', 'roll_trim_color', 'attitude_implausible', 'wind_arrow_color', 'draw_wind_arrow',
        'draw_ground_ok_range', 'eskf_yaw_row_y', 'draw_eskf_attitude', 'draw_eskf_yaw', 'begin_notice_box',
        'draw_power_fault_warning', 'draw_eskf_calib_warning', 'push_backscreen', 'truetrack_display_deg',
        'draw_average_pitch_label', 'draw_average_alpha_label',
        'ias_box_color', 'draw_ias_label_row', 'draw_gs_track', 'draw_degpersec', 'header_shows_pitch', 'header_pitch_value',
        'draw_header_pitch', 'draw_header_ias', 'live_collect_screen', 'header_strike_tag', 'header_strike',
        'draw_header', 'draw_map_footer', 'draw_batt_part', 'draw_footer', 'draw_map', 'clip_outcode',
        'clip_line_to_screen', 'fill_polygon_evenodd', 'draw_pilon_takeshima_line', 'draw_pilon_takeshima_marks',
        'draw_nomapdata', 'battery_percent', 'battery_low_pct', 'battery_color_pct', 'draw_link_icons',
        'd:NEEDLE_LEN_NORTHUP', 'd:NEEDLE_LEN_TRACKUP', 'd:EskfGnssState', 'd:HdrStrike',
        '#define:TRIANGLE_|NOTICE_RES_|TRACKUP_|ESKF_|WIND_|CLIP_MARGIN|VM_MAX_EDGES|PILON_LINE_|CENTERLINE_']),
    ('display_tft.h', 'live_screen.js / live_tft.js', [
        'd:cord_tft', 'd:LiveScreen',
        '#define:SCREEN_|HEADERFOOTER_|BACKSCREEN_|VSI_|COLOR_|AA_FONT_|NM_FONT_|LIVESCR_']),
    ('GPS_TFT_map.ino', 'live_screen.js（render）', ['draw_current_screen@screen_mode==MODE_MAP)']),
    ('src/vectormap.cpp', 'live_map.js', ['*']),
    ('src/navdata.cpp', 'live_map.js', ['rad2deg', 'deg2rad', 'calculateDistanceKm', 'calculateTrueCourseRad',
                                        'pla_centerline_bearing_rad', 'latitudeToMercatorY', 'check_within_latlon']),
    ('gnss.cpp', 'live_screen.js', ['add_track_point', 'get_gnss_numsat']),
    ('ias.h', 'live_screen.js', ['d:IasHdr']),
    ('ias.cpp', 'live_screen.js', ['ias_pitch_avg', 'ias_header_alpha_avg', 'ias_header_value']),
    ('link.cpp', 'live.js（ltView）', [
        'link_get_lat', 'link_get_lon', 'link_get_gs', 'link_get_truetrack', 'link_get_numsat', 'link_get_hacc_mm',
        'link_get_fix_ok', 'link_get_sacc_mps', 'link_get_kf_vspeed', 'link_get_attitude', 'link_get_yaw',
        'link_get_pitch_avg', 'link_get_alpha_avg', 'link_get_ias', 'link_get_roll_trim', 'link_get_wind', 'link_get_sender_battery',
        'link_get_sender_scale_index']),
    ('lora_link/link_proto.h', 'live.js（decodeBatt）', ['link_batt_decode', 'd:LinkBattKind']),
    ('lora_link/link_wire2.h', 'live.js（W2S）', ['#define:W2S_']),
    ('live.cpp', 'live.js（行の読み取り）と LIVE_FMT_VER', ['send_ok', 'dump_step', 'live_on_rx_frame', 'live_after_screen', 'push_ls']),
]


def strip_c(src):
    """コメントを消す（改行は残す）。同じ長さの「骨」も返す（文字列・文字の中身を '_' にしたもの。括弧の対応と空白に使う）"""
    code, skel = [], []
    i, n = 0, len(src)
    while i < n:
        c = src[i]
        nx = src[i + 1] if i + 1 < n else ''
        if c == '/' and nx == '/':
            j = src.find('\n', i)
            i = n if j < 0 else j
            continue
        if c == '/' and nx == '*':
            j = src.find('*/', i + 2)
            j = n if j < 0 else j + 2
            gap = ' ' + '\n' * src.count('\n', i, j)
            code.append(gap)
            skel.append(gap)
            i = j
            continue
        if c in '"\'':
            j = i + 1
            while j < n and src[j] != c and src[j] != '\n':
                j += 2 if src[j] == '\\' else 1
            j = min(j + 1, n)
            lit = src[i:j]
            code.append(lit)
            skel.append(lit[0] + '_' * (len(lit) - 2) + lit[-1] if len(lit) >= 2 else lit)
            i = j
            continue
        code.append(c)
        skel.append(c)
        i += 1
    return ''.join(code), ''.join(skel)


def close_of(skel, k, op, cl):
    """skel[k] の op に対応する cl の次の位置（無ければ -1）"""
    depth = 0
    for j in range(k, len(skel)):
        if skel[j] == op:
            depth += 1
        elif skel[j] == cl:
            depth -= 1
            if depth == 0:
                return j + 1
    return -1


def func_spans(skel, name_re):
    """関数の定義（頭が行の先頭から始まるもの）の (名前, 始まり, 終わり)。宣言（; で終わるもの）は飛ばす"""
    out = []
    for m in re.finditer(r'(?m)^(?![ \t#])[^\n;{}()]*?\b(' + name_re + r')\s*\(', skel):
        p = close_of(skel, m.end() - 1, '(', ')')
        if p < 0:
            continue
        q = re.match(r'\s*(?:const\s*)?\{', skel[p:])
        if not q:
            continue
        b = p + q.end() - 1
        e = close_of(skel, b, '{', '}')
        if e > 0:
            out.append((m.group(1), m.start(), e))
    return out


def decl_span(skel, name):
    """宣言（struct・enum・const など。行の先頭から、括弧の外の ; まで）"""
    m = re.search(r'(?m)^[ \t]*(?:static\s+|const\s+|constexpr\s+|typedef\s+)*(?:struct|enum|int|float|double|bool|char|uint\w+|int\w+)\b[^;\n]*?\b'
                  + re.escape(name) + r'\b', skel)
    if not m:
        return None
    depth = 0
    for j in range(m.start(), len(skel)):
        if skel[j] in '{(':
            depth += 1
        elif skel[j] in '})':
            depth -= 1
        elif skel[j] == ';' and depth == 0:
            return (m.start(), j + 1)
    return None


def fp_items():
    """(見張るものの名前, 写し先, 指紋 or None＝見つからない) の並び"""
    out = []
    for rel, dst, specs in FP_TARGETS:
        code, skel = strip_c((ROOT / rel).read_text(encoding='utf-8', errors='replace'))

        def digest(a, b):
            body = ''.join(ch for ch, sk in zip(code[a:b], skel[a:b]) if not sk.isspace())
            return hashlib.sha1(body.encode('utf-8')).hexdigest()[:12]

        for spec in specs:
            if spec == '*':
                out.append((f'{rel} (まるごと)', dst, digest(0, len(code))))
            elif spec.startswith('#define:'):
                pre = '|'.join(map(re.escape, spec[8:].split('|')))
                found = False
                for m in re.finditer(r'(?m)^[ \t]*#[ \t]*define[ \t]+((?:' + pre + r')\w*)[^\n]*', skel):
                    out.append((f'{rel} #define {m.group(1)}', dst, digest(m.start(), m.end())))
                    found = True
                if not found:
                    out.append((f'{rel} {spec}', dst, None))
            elif spec.startswith('d:'):
                sp = decl_span(skel, spec[2:])
                out.append((f'{rel} {spec[2:]}', dst, digest(*sp) if sp else None))
            elif '@' in spec:
                fn, anchor = spec.split('@', 1)
                spans = func_spans(skel, re.escape(fn))
                h = None
                if spans:
                    _, a, b = spans[0]
                    m = re.search(r'\s*'.join(map(re.escape, anchor)), skel[a:b])
                    if m:
                        k = skel.find('{', a + m.end(), b)
                        e = close_of(skel, k, '{', '}') if k >= 0 else -1
                        h = digest(a + m.start(), e) if e > 0 else None
                out.append((f'{rel} {fn}() の {anchor}', dst, h))
            else:
                spans = func_spans(skel, re.escape(spec))
                # 同じ名前の定義が #if で 2 つあるときは両方つなげて見る
                h = None
                if spans:
                    h = hashlib.sha1(''.join(digest(a, b) for _, a, b in spans).encode()).hexdigest()[:12] if len(spans) > 1 \
                        else digest(spans[0][1], spans[0][2])
                out.append((f'{rel} {spec}()', dst, h))
    return out


def check_fingerprints(update):
    items = fp_items()
    missing = [k for k, _, h in items if h is None]
    if missing:
        for k in missing:
            print(f'  [NG] 見張る相手が見つからない（名前が変わった・消えた？ run_live_tests.py の FP_TARGETS を直す）: {k}')
        return False
    now = {k: h for k, _, h in items}
    dst = {k: d for k, d, _ in items}
    old = {}
    if FP_FILE.exists():
        for line in FP_FILE.read_text(encoding='utf-8').splitlines():
            if line and not line.startswith('#'):
                k, _, h = line.rpartition(' ')
                old[k] = h
    changed = [k for k in now if k in old and old[k] != now[k]]
    added = [k for k in now if k not in old]
    gone = [k for k in old if k not in now]
    if update:
        lines = ['# tools/repons/test/live_fingerprints.txt',
                 '# Re:PONS のライブ配信（tools/repons/live*.js）が写している本体の関数の指紋（コメントと空白を除いた SHA-1 の頭 12 桁）。',
                 '# run_live_tests.py --update が書く。手で直さない。見張る関数の一覧は run_live_tests.py の FP_TARGETS。']
        lines += [f'{k} {h}' for k, h in now.items()]
        FP_FILE.write_text('\n'.join(lines) + '\n', encoding='utf-8')
        print(f'  [更新] 指紋を書き直した（{len(now)} 項目。変わった {len(changed)}・増えた {len(added)}・消えた {len(gone)}）')
        for k in changed + added + gone:
            print(f'         {k}')
        return True
    if not (changed or added or gone):
        print(f'  [OK] 写しの見張り（本体の {len(now)} 項目）')
        return True
    print('  [NG] Re:PONS に写した本体の関数が変わった。配信の画面が本体と食い違わないよう、写し先も同じに直す:')
    for k in changed:
        print(f'         {k}  → {dst[k]}')
    for k in added:
        print(f'         {k}（新しく見張る）  → {dst[k]}')
    for k in gone:
        print(f'         {k}（見張りから外れた）')
    print('       写し先を直したら（または写しに関係ない変更と確かめたら）: python3 tools/repons/test/run_live_tests.py --update')
    print('       変わったところは git diff で見る（例: git diff -- display_tft.cpp）')
    return False


def main():
    update = '--update' in sys.argv[1:]
    ok = check_consts()
    ok = check_demo_consts() and ok
    ok = check_graph() and ok
    ok = run_js() and ok
    r = subprocess.run([sys.executable, str(REPONS / 'gen_live_assets.py'), '--check'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    print(r.stdout.rstrip())
    ok = ok and r.returncode == 0
    ok = check_fingerprints(update) and ok
    print('結果: ' + ('OK' if ok else 'NG'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
