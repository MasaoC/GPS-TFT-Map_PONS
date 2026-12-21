#!/usr/bin/env python3
# ============================================================
# File    : tools/flight_report/flight_report.py
# Project : PONS v7.1 / v7.2
# Role    : 飛行のあと、SD の log.txt と飛行 CSV から、TODO §1 で見る項目（GNSS の上下速度の門・加速度のガード・
#           発進の前後のピッチ）を 1 枚の HTML にまとめる。
# Author  : MasaoC (@masao_mobile)
# Updated : 2026/12/20
# ============================================================
"""
飛行のあとのレポート（標準ライブラリだけで動く。出力は 1 つの HTML で、開くのにネットは要らない）。

■ 使い方
  SD を PC にコピーしたフォルダ（log.txt と data/ がある所）を渡す:
      python3 tools/flight_report/flight_report.py ~/pons_logs/2026-12-20
  CSV を選ぶとき（複数可）:
      python3 tools/flight_report/flight_report.py ~/pons_logs/2026-12-20 --csv data/2026-12-20_1305.csv
  出力は既定で <フォルダ>/analysis/flight_report_<CSV の名前>.html（-o で変えられる）。
  動いた区間が無い CSV は飛ばす。SD のカードそのものではなく、PC へコピーしたフォルダで使う。

■ 何を見るか（docs/pons_todo.md §1）
  - 動いた区間（対地 3 m/s 以上が 5 秒続いた所。端は 2 m/s を切った所）ごとに 1 節。
  - GNSS の上下速度をバリオに入れた数と捨てた理由（log.txt の毎分の `vsi gnss` 行。`innov=` は湖面の反射の疑い、`consist=` は食い違いの門）。
  - 加速度のガード（`VARIO: IMU accel ignored` / `back after`）。
  - 発進の前後のピッチ（CSV の pitch・pitch_avg）と、そのころの ESKF の行（ESKF ACCEL・ESKF YAW INIT・APPLY など）。

■ 時刻の合わせ方
  CSV の date・time は JST。log.txt の行頭は起動からの秒なので、その起動の `GNSS TIME: … UTC` の行で絶対時刻にする。
  GNSS TIME の行が無い起動は使わない（毎分の行の「HH:MM JST」には日付が無く、別の日の起動を取り違えるため）。
  行頭の秒は整数なので、ログの出来事の時刻は ±1 秒ずれうる。
"""

import argparse
import bisect
import csv
import html
import json
import math
import os
import re
import sys
from datetime import datetime, timedelta, timezone

JST = timezone(timedelta(hours=9))

# ---- 区間の切り出し ----
SEG_MOVE_MPS = 3.0       # 動いているとみなす対地速度 [m/s]
SEG_EDGE_MPS = 2.0       # 区間の端（ファームの「飛んでいる」の門と同じ 2 m/s）
SEG_MIN_MOVE_S = 5.0     # 3 m/s 以上がこれだけ続いたら「動いた」
SEG_MERGE_GAP_S = 10.0   # これより短い止まり・欠けはつなぐ
SEG_MIN_S = 20.0         # 既定の最短区間 [s]（--min-sec）
EDGE_GAP_S = 2.0         # 端を伸ばすとき、行がこれより空いたら止める

# ---- 図の範囲 ----
WIN_PRE_S = 60.0         # 区間の図は発進の 60 秒前から
WIN_POST_S = 30.0        # 止まった 30 秒後まで
TO_PRE_S = 20.0          # 発進の前後の図
TO_POST_S = 60.0
EVENT_PRE_S = 120.0      # 出来事の表は発進の 2 分前から
LINE_GAP_S = 2.5         # 線はこれより空いた所で切る
GNSS_DIFF_HALF_S = 1.0   # GNSS 高度の差分は ±1 秒

# ---- log.txt の行 ----
RE_LINE = re.compile(r'^(\d{1,7}):(.*)$')
RE_GNSS_TIME = re.compile(r'^GNSS TIME: (\d{4})-(\d\d)-(\d\d) (\d\d):(\d\d):(\d\d) UTC')
RE_BOOT = re.compile(r'^BOOT PONS (\S+) build (\d+)')
RE_VSI = re.compile(r'^vsi gnss used=(\d+) sats=(\d+) sacc=(\d+) vacc=(\d+) innov=(\d+)'
                    r'(?: consist=(\d+))?(?: rescued=(\d+))?')
RE_ACC_ON = re.compile(r'^VARIO: IMU accel ignored \(a=([-+\d.]+) lp=([-+\d.]+) m/s2, bias ([-+\d.]+) kept\)'
                       r' -> baro only, \+(\d+)')
RE_ACC_OFF = re.compile(r'^VARIO: IMU accel back after ([\d.]+)s')
RE_ESKF_ACCEL = re.compile(r'^ESKF ACCEL: start detected \((.*?)\), undid ([\d.]+) deg')
RE_YAW_INIT = re.compile(r'^ESKF YAW INIT: (.*?) mag=\S+ coh=\S+ corr-trk=\S+ deg sigma=([\d.]+) deg gs=([\d.]+)')
RE_APPLY = re.compile(r'^ESKF APPLY done R([-+\d.]+) P([-+\d.]+)')

# 出来事の表に載せる行（頭の一致）と、表の「種類」
EVENT_KINDS = [
    ('BOOT PONS', '起動'),
    ('BOOT WATCH', '起動の見張り'),
    ('GNSS FIXED', 'GNSS 測位'),
    ('ESKF ACCEL', '発進の検出'),
    ('ESKF YAW INIT', '方位の確定'),
    ('ESKF RELEVEL', '傾きの置き直し'),
    ('ESKF IMU GAP', 'IMU の途絶'),
    ('ESKF GYRO SAT', 'ジャイロの飽和'),
    ('ESKF APPLY', 'APPLY'),
    ('ESKF CALIBRATION', '較正が要る'),
    ('GROUND ROLL', '地上の傾き'),
    ('GROUND PITCH', '地上の傾き'),
    ('IAS* GAMMA', 'IAS* の経路角補正'),
    ('VARIO: IMU accel ignored', '加速度のガード'),
    ('VARIO: IMU accel back', '加速度のガード'),
    ('GYRO BIAS', 'ジャイロのゼロ点'),
    ('ROLL TRIM', 'ロールのトリム'),
]


# ============================================================
#  読み込み
# ============================================================
def fnum(s):
    """CSV の欄を数にする。空欄・数でないものは None（0 にしない）。"""
    if s is None:
        return None
    s = s.strip()
    if not s:
        return None
    try:
        v = float(s)
    except ValueError:
        return None
    return v if math.isfinite(v) else None


def parse_jst(date_s, time_s):
    """CSV の date（YYYY-MM-DD）と time（HH:MM:SS.cc、JST）を UNIX 秒にする。読めなければ None。"""
    try:
        y, mo, d = (int(x) for x in date_s.strip().split('-'))
        hh, mm, ss = time_s.strip().split(':')
        if y < 2020:
            return None
        return datetime(y, mo, d, int(hh), int(mm), tzinfo=JST).timestamp() + float(ss)
    except (AttributeError, ValueError):
        return None


CSV_KEYS = {
    'lat': 'latitude', 'lon': 'longitude', 'gs': 'gs', 'galt': 'GNSS_Altitude', 'kfalt': 'KF_Altitude',
    'vs': 'KF_Vspeed', 'nsat': 'numsat', 'roll': 'roll', 'pitch': 'pitch', 'pavg': 'pitch_avg',
    'yacc': 'yaw_acc95', 'ias': 'tas_mps', 'alpha': 'alpha_avg',
}


def read_flight_csv(path):
    rows = []
    with open(path, newline='', encoding='utf-8', errors='replace') as f:
        rd = csv.DictReader(f)
        for d in rd:
            t = parse_jst(d.get('date'), d.get('time'))
            if t is None:
                continue
            r = {'t': t}
            for k, col in CSV_KEYS.items():
                r[k] = fnum(d.get(col))
            rows.append(r)
    rows.sort(key=lambda r: r['t'])
    add_gnss_vs(rows)
    return rows


def add_gnss_vs(rows):
    """GNSS 高度の ±1 秒の差分 [m/s]（'gvs'）。バリオの V/S と並べて、GNSS の上下が暴れた所を見るため。"""
    ts = [r['t'] for r in rows]
    for i, r in enumerate(rows):
        r['gvs'] = None
        a = bisect.bisect_left(ts, r['t'] - GNSS_DIFF_HALF_S)
        b = bisect.bisect_right(ts, r['t'] + GNSS_DIFF_HALF_S) - 1
        if a >= b:
            continue
        ra, rb = rows[a], rows[b]
        dt = rb['t'] - ra['t']
        if dt < GNSS_DIFF_HALF_S or ra['galt'] is None or rb['galt'] is None:
            continue
        r['gvs'] = (rb['galt'] - ra['galt']) / dt


def parse_log(text):
    """log.txt を起動ごとに分ける（Re:PONS の logview.js の parseLogText と同じ区切り方）。"""
    sessions = []
    cur = None
    prev = -1

    def new_session():
        s = {'lines': [], 'base_utc': None, 'ver': '', 'build': '', 'has_boot': False, 'has_sd': False}
        sessions.append(s)
        return s

    for raw in text.splitlines():
        if not raw:
            continue
        m = RE_LINE.match(raw)
        s = int(m.group(1)) if m else max(prev, 0)
        msg = m.group(2) if m else raw
        is_sd = msg.startswith('SD INIT')
        is_boot = msg.startswith('BOOT PONS ')
        if cur is None:
            cur = new_session()
        elif m and (s < prev or (s <= 2 and ((is_sd and cur['has_sd']) or (is_boot and cur['has_boot'])))):
            cur = new_session()
        if m:
            prev = s
        cur['lines'].append((s, msg))
        if is_sd:
            cur['has_sd'] = True
        if is_boot:
            cur['has_boot'] = True
            mb = RE_BOOT.match(msg)
            if mb:
                cur['ver'], cur['build'] = mb.group(1), mb.group(2)
        if cur['base_utc'] is None:
            mt = RE_GNSS_TIME.match(msg)
            if mt:
                y, mo, d, hh, mi, ss = (int(x) for x in mt.groups())
                cur['base_utc'] = datetime(y, mo, d, hh, mi, ss, tzinfo=timezone.utc).timestamp() - s
    return sessions


def event_kind(msg):
    for head, label in EVENT_KINDS:
        if msg.startswith(head):
            return label
    return None


def collect_events(sessions):
    """時刻の分かる起動の行を、絶対時刻つきの出来事にする。"""
    vsi, acc_spans, events, applies, boots = [], [], [], [], []
    for si, sess in enumerate(sessions):
        base = sess['base_utc']
        if base is None:
            continue
        s_first = sess['lines'][0][0] if sess['lines'] else 0
        s_last = sess['lines'][-1][0] if sess['lines'] else 0
        boots.append({'sess': si, 't0': base + s_first, 't1': base + s_last, 'ver': sess['ver'],
                      'build': sess['build'], 'has_boot': sess['has_boot']})
        open_acc = None
        for s, msg in sess['lines']:
            t = base + s
            m = RE_VSI.match(msg)
            if m:
                g = [int(x) if x is not None else None for x in m.groups()]
                vsi.append({'t': t, 'sess': si, 'used': g[0], 'sats': g[1], 'sacc': g[2], 'vacc': g[3],
                            'innov': g[4], 'consist': g[5], 'rescued': g[6]})
                continue
            m = RE_ACC_ON.match(msg)
            if m:
                if open_acc is not None:     # 戻りの行が無いまま次が来た（戻りは書いた回だけ出る）
                    open_acc['t1'] = None
                    acc_spans.append(open_acc)
                open_acc = {'t0': t, 't1': None, 'a': float(m.group(1)), 'lp': float(m.group(2)),
                            'bias': float(m.group(3)), 'skipped': int(m.group(4)), 'sess': si}
            m2 = RE_ACC_OFF.match(msg)
            if m2 and open_acc is not None:
                open_acc['t1'] = open_acc['t0'] + float(m2.group(1))
                acc_spans.append(open_acc)
                open_acc = None
            ma = RE_APPLY.match(msg)
            if ma:
                applies.append({'t': t, 'r': float(ma.group(1)), 'p': float(ma.group(2))})
            kind = event_kind(msg)
            if kind:
                events.append({'t': t, 'kind': kind, 'msg': msg, 'sess': si})
        if open_acc is not None:
            acc_spans.append(open_acc)
    vsi.sort(key=lambda e: e['t'])
    acc_spans.sort(key=lambda e: e['t0'])
    events.sort(key=lambda e: e['t'])
    applies.sort(key=lambda e: e['t'])
    return {'vsi': vsi, 'acc': acc_spans, 'events': events, 'applies': applies, 'boots': boots,
            'n_sessions': len(sessions), 'n_timed': len(boots)}


# ============================================================
#  区間
# ============================================================
def find_segments(rows, min_s=SEG_MIN_S):
    """動いた区間 [(t0, t1, i0, i1)]。3 m/s 以上が 5 秒続いた所を 2 m/s を切るまで伸ばす。"""
    runs = []
    cur = None
    for i, r in enumerate(rows):
        g = r['gs']
        if g is None or g < SEG_MOVE_MPS:
            continue
        if cur is not None and r['t'] - rows[cur[1]]['t'] <= SEG_MERGE_GAP_S:
            cur[1] = i
        else:
            if cur is not None:
                runs.append(cur)
            cur = [i, i]
    if cur is not None:
        runs.append(cur)
    runs = [r for r in runs if rows[r[1]]['t'] - rows[r[0]]['t'] >= SEG_MIN_MOVE_S]

    segs = []
    for i0, i1 in runs:
        while i0 > 0 and rows[i0 - 1]['gs'] is not None and rows[i0 - 1]['gs'] >= SEG_EDGE_MPS \
                and rows[i0]['t'] - rows[i0 - 1]['t'] <= EDGE_GAP_S:
            i0 -= 1
        while i1 + 1 < len(rows) and rows[i1 + 1]['gs'] is not None and rows[i1 + 1]['gs'] >= SEG_EDGE_MPS \
                and rows[i1 + 1]['t'] - rows[i1]['t'] <= EDGE_GAP_S:
            i1 += 1
        if segs and rows[i0]['t'] - segs[-1][1] <= SEG_MERGE_GAP_S:
            segs[-1] = (segs[-1][0], rows[i1]['t'], segs[-1][2], i1)
        else:
            segs.append((rows[i0]['t'], rows[i1]['t'], i0, i1))
    return [s for s in segs if s[1] - s[0] >= min_s]


def haversine_m(a, b):
    la1, lo1, la2, lo2 = map(math.radians, (a['lat'], a['lon'], b['lat'], b['lon']))
    h = math.sin((la2 - la1) / 2) ** 2 + math.cos(la1) * math.cos(la2) * math.sin((lo2 - lo1) / 2) ** 2
    return 2 * 6371000.0 * math.asin(min(1.0, math.sqrt(h)))


def stats(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return None
    return {'n': len(v), 'mean': sum(v) / len(v), 'min': min(v), 'max': max(v)}


def col_in(rows, key, a, b):
    return [r[key] for r in rows if a <= r['t'] < b]


def value_at(rows, key, t, tol=1.0):
    ts = [r['t'] for r in rows]
    i = bisect.bisect_left(ts, t)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(rows) and rows[j][key] is not None and abs(rows[j]['t'] - t) <= tol:
            if best is None or abs(rows[j]['t'] - t) < abs(rows[best]['t'] - t):
                best = j
    return rows[best][key] if best is not None else None


def overlaps(a0, a1, b0, b1):
    return a0 < b1 and b0 < a1


def analyze_segment(seg, rows, ev):
    t0, t1, i0, i1 = seg
    w0 = max(rows[0]['t'], t0 - WIN_PRE_S)
    w1 = min(rows[-1]['t'], t1 + WIN_POST_S)
    srows = rows[i0:i1 + 1]
    dist = 0.0
    for a, b in zip(srows, srows[1:]):
        if None not in (a['lat'], a['lon'], b['lat'], b['lon']) and b['t'] - a['t'] <= EDGE_GAP_S:
            dist += haversine_m(a, b)

    # 毎分の vsi gnss（行の時刻 T は「T−60〜T の 60 秒」の数）
    vsi_win = [v for v in ev['vsi'] if overlaps(v['t'] - 60, v['t'], w0, w1)]
    vsi_flight = [v for v in vsi_win if overlaps(v['t'] - 60, v['t'], t0, t1)]
    tot = {}
    for k in ('used', 'sats', 'sacc', 'vacc', 'innov', 'consist', 'rescued'):
        vals = [v[k] for v in vsi_flight if v[k] is not None]
        tot[k] = sum(vals) if vals else None      # 行が無い・古い版で項目が無いときは None
    n_all = sum(v['used'] + v['sats'] + v['sacc'] + v['vacc'] + v['innov'] + (v['consist'] or 0) for v in vsi_flight)

    acc = [a for a in ev['acc'] if overlaps(a['t0'], a['t1'] if a['t1'] is not None else a['t0'] + 1, w0, w1)]
    acc_flight = [a for a in acc if overlaps(a['t0'], a['t1'] if a['t1'] is not None else a['t0'] + 1, t0, t1)]

    events = [e for e in ev['events'] if t0 - EVENT_PRE_S <= e['t'] <= t1 + WIN_POST_S]
    # 発進に効いている方位の確定: 決まった方位は止まっても下ろさないので、発進の時点の起動の中で発進より前の最後の
    # ESKF YAW INIT。方位を捨てるのは `ESKF GYRO SAT … heading dropped` だけで、捨てたあとは次の発進で入れ直すので、
    # 発進より前に捨てていたら、そのあとの確定を使う。発進より前に無ければ、発進のあとの最初。
    sess_t0 = next((b['sess'] for b in ev['boots'] if b['t0'] <= t0 <= b['t1'] + 1), None)
    drops = [e['t'] for e in ev['events'] if e['kind'] == 'ジャイロの飽和' and e['sess'] == sess_t0
             and e['t'] <= t0 and 'heading dropped' in e['msg']]
    last_drop = drops[-1] if drops else None
    yaw_all = [e for e in ev['events'] if e['kind'] == '方位の確定' and e['sess'] == sess_t0 and e['t'] <= t1]
    yaw_before = [e for e in yaw_all if e['t'] <= t0 and (last_drop is None or e['t'] > last_drop)]
    yaw_init = yaw_before[-1] if yaw_before else next((e for e in yaw_all if e['t'] > t0), None)
    yaw_dropped = last_drop if last_drop is not None and any(e['t'] < last_drop for e in yaw_all) else None
    accel_starts = [e for e in events if e['kind'] == '発進の検出' and t0 - 30 <= e['t'] <= t0 + 30]
    reboots = [b for b in ev['boots'] if b['has_boot'] and t0 < b['t0'] <= t1]
    sess_here = [b for b in ev['boots'] if overlaps(b['t0'], b['t1'] + 1, t0, t1)]
    last_apply = None
    for a in ev['applies']:
        if a['t'] <= t0:
            last_apply = a

    takeoff = {
        'pre': stats(col_in(rows, 'pitch', t0 - 5, t0)),
        'first10': stats(col_in(rows, 'pitch', t0, t0 + 10)),
        'next50': stats(col_in(rows, 'pitch', t0 + 10, t0 + 60)),
        'pavg_t0': value_at(rows, 'pavg', t0),
        'yacc_t0': value_at(rows, 'yacc', t0),
        'gs10': value_at(rows, 'gs', t0 + 10),
    }
    return {
        't0': t0, 't1': t1, 'w0': w0, 'w1': w1, 'dist': dist,
        'gs': stats([r['gs'] for r in srows]), 'ias': stats([r['ias'] for r in srows]),
        'vs': stats([r['vs'] for r in srows]), 'nsat': stats([r['nsat'] for r in srows]),
        'vsi_win': vsi_win, 'vsi_flight': vsi_flight, 'vsi_tot': tot, 'vsi_all': n_all,
        'acc': acc, 'acc_flight': acc_flight, 'events': events, 'yaw_init': yaw_init, 'yaw_dropped': yaw_dropped,
        'accel_starts': accel_starts, 'reboots': reboots, 'sessions': sess_here, 'last_apply': last_apply,
        'takeoff': takeoff,
    }


# ============================================================
#  HTML
# ============================================================
def esc(s):
    return html.escape(str(s), quote=True)


def clock(t):
    return datetime.fromtimestamp(t, JST).strftime('%H:%M:%S')


def rel(t, t0):
    d = t - t0
    return ('+' if d >= 0 else '−') + f'{abs(d):.0f} 秒'


def fmt(v, nd=1, unit=''):
    if v is None:
        return '—'
    return f'{v:.{nd}f}{unit}'


def fmt_dur(s):
    s = int(round(s))
    return f'{s // 60} 分 {s % 60} 秒' if s >= 60 else f'{s} 秒'


def series(rows, key, w0, w1):
    return [[round(r['t'], 2), round(r[key], 3)] for r in rows if w0 <= r['t'] <= w1 and r[key] is not None]


def build_charts(k, a, rows):
    t0, t1, w0, w1 = a['t0'], a['t1'], a['w0'], a['w1']
    refs = [{'t': t0, 'label': '発進'}, {'t': t1, 'label': '止まった'}]
    to0, to1 = max(rows[0]['t'], t0 - TO_PRE_S), min(rows[-1]['t'], t0 + TO_POST_S)
    to_refs = [{'t': t0, 'label': '発進'}]
    for e in a['events']:
        if to0 <= e['t'] <= to1 and e['kind'] in ('発進の検出', '方位の確定', '傾きの置き直し', 'ジャイロの飽和', 'IMU の途絶'):
            to_refs.append({'t': e['t'], 'label': e['kind']})
    spans = []
    for s in a['acc']:
        spans.append({'t0': s['t0'], 't1': s['t1'] if s['t1'] is not None else s['t0'] + 1,
                      'label': '気圧だけ' if s['t1'] is not None else '気圧だけ（戻りの行なし）'})
    cols = []
    for v in a['vsi_win']:
        other = v['sats'] + v['sacc'] + v['vacc']
        extra = [['うち rescued（食い違ったが高度が合っていた）', v['rescued']],
                 ['sats（衛星数）', v['sats']], ['sacc', v['sacc']], ['vacc', v['vacc']]]
        cols.append({'t0': v['t'] - 60, 't1': v['t'], 'vals': [v['used'], v['innov'], v['consist'] or 0, other],
                     'extra': extra, 'partial': not (t0 <= v['t'] - 60 and v['t'] <= t1)})
    return {
        f's{k}-speed': {'type': 'line', 'x0': w0, 'x1': w1, 't0': t0, 'unit': 'm/s', 'zero': True, 'refs': refs,
                        'series': [{'name': '対地速度', 'slot': 1, 'pts': series(rows, 'gs', w0, w1)},
                                   {'name': 'IAS*（推定）', 'slot': 2, 'pts': series(rows, 'ias', w0, w1)}]},
        f's{k}-vs': {'type': 'line', 'x0': w0, 'x1': w1, 't0': t0, 'unit': 'm/s', 'zero': True, 'refs': refs,
                     'spans': spans,
                     'series': [{'name': 'V/S（バリオ）', 'slot': 1, 'pts': series(rows, 'vs', w0, w1)},
                                {'name': 'GNSS 高度の 2 秒差分', 'slot': 2, 'pts': series(rows, 'gvs', w0, w1)}]},
        f's{k}-vsi': {'type': 'stack', 'x0': w0, 'x1': w1, 't0': t0, 'unit': '回/分', 'refs': refs,
                      'cats': [{'name': 'used（入れた）', 'slot': 1}, {'name': 'innov（反射の疑い）', 'slot': 2},
                               {'name': 'consist（食い違い）', 'slot': 3}, {'name': '条件外（衛星数・sAcc・vAcc）', 'slot': 4}],
                      'cols': cols},
        f's{k}-att': {'type': 'line', 'x0': w0, 'x1': w1, 't0': t0, 'unit': '°', 'zero': True, 'refs': refs,
                      'series': [{'name': 'ピッチ P', 'slot': 1, 'pts': series(rows, 'pitch', w0, w1)},
                                 {'name': '平均ピッチ P̄', 'slot': 2, 'pts': series(rows, 'pavg', w0, w1)},
                                 {'name': '平均迎角 ᾱ', 'slot': 3, 'pts': series(rows, 'alpha', w0, w1)}]},
        f's{k}-to-gs': {'type': 'line', 'x0': to0, 'x1': to1, 't0': t0, 'unit': 'm/s', 'zero': True, 'h': 110,
                        'refs': to_refs, 'series': [{'name': '対地速度', 'slot': 1, 'pts': series(rows, 'gs', to0, to1)}]},
        f's{k}-to-pitch': {'type': 'line', 'x0': to0, 'x1': to1, 't0': t0, 'unit': '°', 'zero': True, 'refs': to_refs,
                           'series': [{'name': 'ピッチ P', 'slot': 1, 'pts': series(rows, 'pitch', to0, to1)},
                                      {'name': '平均ピッチ P̄', 'slot': 2, 'pts': series(rows, 'pavg', to0, to1)}]},
    }


def tile(label, value, note=''):
    n = f'<div class="tile-note">{esc(note)}</div>' if note else ''
    return f'<div class="tile"><div class="tile-label">{esc(label)}</div><div class="tile-value">{esc(value)}</div>{n}</div>'


def chart_div(cid, title, desc):
    return (f'<figure class="chart"><figcaption><span class="chart-title">{esc(title)}</span>'
            f'<span class="chart-desc">{esc(desc)}</span></figcaption>'
            f'<div class="chart-host" data-chart="{esc(cid)}"></div></figure>')


def table(head, body, cls='data'):
    h = ''.join(f'<th>{esc(x)}</th>' for x in head)
    rows = ''.join('<tr>' + ''.join(f'<td>{c}</td>' for c in r) + '</tr>' for r in body)
    return f'<div class="table-wrap"><table class="{cls}"><thead><tr>{h}</tr></thead><tbody>{rows}</tbody></table></div>'


def section_html(k, a, rows):
    t0, t1 = a['t0'], a['t1']
    out = [f'<section class="seg" id="seg{k}">',
           f'<h2>区間 {k + 1}: {esc(clock(t0))}〜{esc(clock(t1))} JST（{esc(fmt_dur(t1 - t0))}）</h2>']

    tot, n_all = a['vsi_tot'], a['vsi_all']
    used_share = f"{tot['used'] / n_all * 100:.0f}%" if a['vsi_flight'] and n_all else '—'
    yaw_txt = rel(a['yaw_init']['t'], t0) if a['yaw_init'] else '—'
    out.append('<div class="tiles">' + ''.join([
        tile('時間', fmt_dur(t1 - t0)),
        tile('距離', f"{a['dist'] / 1000:.2f} km"),
        tile('対地速度の最大', fmt(a['gs']['max'] if a['gs'] else None, 1, ' m/s')),
        tile('GNSS の上下速度を入れた割合', used_share, f"{tot['used'] or 0} / {n_all} 回" if a['vsi_flight'] else 'vsi gnss の行なし'),
        tile('innov（反射の疑い）', '—' if not a['vsi_flight'] else str(tot['innov'] or 0)),
        tile('consist（食い違い）', '—' if not a['vsi_flight'] else ('—' if tot['consist'] is None else str(tot['consist']))),
        tile('加速度のガード', f"{len(a['acc_flight'])} 回"),
        tile('方位の確定（発進から）', yaw_txt),
    ]) + '</div>')

    notes = []
    if a['reboots']:
        notes.append('<p class="flag"><span class="flag-icon" aria-hidden="true">!</span><strong>区間の中で起動し直している</strong>'
                     + '（' + '、'.join(esc(clock(b['t0'])) for b in a['reboots']) + ' JST）。出来事の表を見る。</p>')
    if not a['sessions']:
        notes.append('<p class="flag"><span class="flag-icon" aria-hidden="true">!</span><strong>log.txt にこの時間の起動が無い</strong>'
                     '（GNSS TIME の行がある起動だけを使う）。GNSS の上下速度・加速度のガード・ESKF の行は出せない。</p>')
    else:
        vers = sorted({f"{b['ver']}（build {b['build']}）" if b['ver'] else '版の行なし' for b in a['sessions']})
        notes.append(f'<p class="meta">ファーム: {esc("・".join(vers))}</p>')
    out.extend(notes)

    # ---- GNSS の上下速度 ----
    out.append('<h3>GNSS の上下速度（バリオに入れたか）</h3>')
    out.append('<p class="explain">毎分の <code>vsi gnss</code> 行（2 Hz なので 1 分で最大 120）。<code>innov</code> は残差の門で捨てた数'
               '（湖面の反射の疑い）、<code>consist</code> は加速度計の積分と GNSS を入れない KF の両方と食い違って捨てた数、'
               '<code>rescued</code> はそう食い違ったが GNSS の高度の変わり方が合っていたので入れた数（<code>used</code> に含む）。'
               '下の V/S の図の灰色の帯は、加速度のガードで気圧だけにしていた間。</p>')
    out.append(chart_div(f's{k}-vs', 'V/S と GNSS 高度の差分', 'm/s'))
    out.append(chart_div(f's{k}-vsi', '毎分の vsi gnss', '回/分。各列はその行までの 60 秒'))
    if a['vsi_win']:
        body = []
        for v in a['vsi_win']:
            part = '' if overlaps(v['t'] - 60, v['t'], t0, t1) else '（区間の外）'
            body.append([esc(clock(v['t'] - 60)) + '〜' + esc(clock(v['t'])) + esc(part),
                         str(v['used']), str(v['sats']), str(v['sacc']), str(v['vacc']), str(v['innov']),
                         '—' if v['consist'] is None else str(v['consist']),
                         '—' if v['rescued'] is None else str(v['rescued'])])
        out.append(table(['60 秒（JST）', 'used', 'sats', 'sacc', 'vacc', 'innov', 'consist', 'rescued'], body))
    else:
        out.append('<p class="none">この範囲に <code>vsi gnss</code> の行が無い。</p>')

    # ---- 加速度のガード ----
    out.append('<h3>加速度のガード</h3>')
    out.append('<p class="explain">鉛直の加速度がありえない値の間、バリオは加速度を使わず気圧だけで回す。ログは 10 秒に 1 回までなので、'
               '省いた回数は次の行の <code>+N</code>（その前の 10 秒ほどの間に出入りした数）。戻りの行は、書いた回だけ出る。</p>')
    if a['acc']:
        body = []
        for s in a['acc']:
            dur = f"{s['t1'] - s['t0']:.1f} 秒" if s['t1'] is not None else '戻りの行なし'
            body.append([esc(clock(s['t0'])), esc(rel(s['t0'], t0)), esc(dur), fmt(s['a'], 1), fmt(s['lp'], 1),
                         fmt(s['bias'], 2), str(s['skipped'])])
        out.append(table(['入った（JST）', '発進から', '気圧だけの長さ', 'a [m/s²]', 'lp [m/s²]', 'bias', '+N（省いた回数）'], body))
    else:
        out.append('<p class="none">この範囲では入っていない。</p>')

    # ---- 発進の前後のピッチ ----
    tk = a['takeoff']
    out.append('<h3>発進の前後のピッチ</h3>')
    out.append('<p class="explain">発進は、対地 3 m/s 以上が 5 秒続いた区間の始まり（2 m/s を超えた所）。滑走や台からの加速を傾きと'
               '取り違えると、発進の直後にピッチがずれる。方位が決まる前（ESKF YAW INIT より前）の加速に気をつけて見る。'
               '「—」は CSV のその欄が空（起動の直後・IMU の準備前など）。</p>')
    out.append('<div class="pair">' + chart_div(f's{k}-to-gs', '対地速度', 'm/s') +
               chart_div(f's{k}-to-pitch', 'ピッチ', '°') + '</div>')

    def st(sv):
        return '—' if sv is None else f"{sv['mean']:+.1f}°（{sv['min']:+.1f}〜{sv['max']:+.1f}）"
    body = [
        ['発進の前 5 秒のピッチ（平均・最小〜最大）', esc(st(tk['pre']))],
        ['発進から 10 秒のピッチ', esc(st(tk['first10']))],
        ['発進の 10〜60 秒のピッチ', esc(st(tk['next50']))],
        ['発進の時点の平均ピッチ P̄', esc(fmt(tk['pavg_t0'], 1, '°'))],
        ['発進の時点の方位の精度（yaw_acc95）', esc(fmt(tk['yacc_t0'], 1, '°'))],
        ['発進の 10 秒後の対地速度', esc(fmt(tk['gs10'], 1, ' m/s'))],
    ]
    la = a['last_apply']
    body.append(['最後の APPLY', esc(f"R{la['r']:+.2f} P{la['p']:+.2f}（{clock(la['t'])} JST・発進の {fmt_dur(t0 - la['t'])}前）")
                 if la else 'log.txt に無い（時刻の分かる起動の中で）'])
    e = a['yaw_init']
    if e:
        m = RE_YAW_INIT.match(e['msg'])
        txt = f"{m.group(1)}・σ {m.group(2)}°・対地 {m.group(3)} m/s" if m else e['msg']
        when = f"{clock(e['t'])} JST・発進 {rel(e['t'], t0)}"
        drop = a['yaw_dropped']
        body.append(['発進に効いている方位の確定（ESKF YAW INIT）', esc(f"{when}: {txt}")
                     + (esc(f"（その前の確定は {clock(drop)} JST のジャイロの飽和で捨てた）") if drop is not None else '')])
    else:
        body.append(['発進に効いている方位の確定（ESKF YAW INIT）', 'この起動の中に無い（区間の中で方位が決まっていない）'])
    for e in a['accel_starts']:
        m = RE_ESKF_ACCEL.match(e['msg'])
        txt = f"{m.group(1)} で検出・寄せた傾き {m.group(2)}° を取り消し" if m else e['msg']
        body.append(['発進の検出（ESKF ACCEL）', esc(f"{rel(e['t'], t0)}: {txt}")])
    out.append(table(['項目', '値'], body, cls='kv'))

    # ---- 姿勢の全体 ----
    out.append('<h3>区間全体の姿勢</h3>')
    out.append(chart_div(f's{k}-att', 'ピッチ・平均ピッチ・平均迎角', '°'))
    out.append(chart_div(f's{k}-speed', '対地速度と IAS*', 'm/s'))

    # ---- 出来事 ----
    out.append('<h3>ESKF・起動などの行</h3>')
    if a['events']:
        body = [[esc(clock(e['t'])), esc(rel(e['t'], t0)), esc(e['kind']), f'<code>{esc(e["msg"])}</code>']
                for e in a['events']]
        out.append(table(['JST', '発進から', '種類', 'log.txt の行'], body, cls='data events'))
    else:
        out.append('<p class="none">発進の 2 分前から止まった 30 秒後までに、対象の行は無い。</p>')

    # ---- 数値の表（図の表の代わり） ----
    trs = []
    last_sec = None
    for r in rows:
        if not (a['w0'] <= r['t'] <= a['w1']):
            continue
        sec = int(r['t'])
        if sec == last_sec:
            continue
        last_sec = sec
        trs.append([esc(clock(r['t'])), esc(rel(r['t'], t0)), fmt(r['gs']), fmt(r['ias']), fmt(r['vs'], 2), fmt(r['gvs'], 2),
                    fmt(r['pitch'], 1), fmt(r['pavg'], 1), fmt(r['alpha'], 1), fmt(r['nsat'], 0)])
    out.append('<details class="numbers"><summary>図の数値の表（1 秒ごと）</summary>' +
               table(['JST', '発進から', '対地 [m/s]', 'IAS* [m/s]', 'V/S [m/s]', 'GNSS 差分 [m/s]', 'P [°]', 'P̄ [°]', 'ᾱ [°]', '衛星'],
                     trs) + '</details>')
    out.append('</section>')
    return '\n'.join(out)


CSS = r'''
.viz-root{color-scheme:light;--surface-1:#ffffff;--page:#f9f9f9;--text-primary:#191919;--text-secondary:#666666;
 --grid:#e7e7e7;--axis:#c2c2c2;--border:rgba(11,11,11,0.10);--span-fill:rgba(102,102,102,0.12);
 --s1:#257de0;--s2:#f47230;--s3:#00b894;--s4:#f2a600;--serious:#f18a59}
@media (prefers-color-scheme: dark){.viz-root{color-scheme:dark;--surface-1:#191919;--page:#0b0b0b;--text-primary:#efefef;
 --text-secondary:#9c9c9c;--grid:#303030;--axis:#474747;--border:rgba(255,255,255,0.10);--span-fill:rgba(156,156,156,0.16);
 --s1:#338ced;--s2:#e76624;--s3:#00a888;--s4:#d28e05}}
html,body{margin:0;background:var(--page)}
.viz-root{font-family:system-ui,-apple-system,"Segoe UI","Hiragino Sans","Noto Sans JP",sans-serif;color:var(--text-primary);
 background:var(--page);max-width:1080px;margin:0 auto;padding:20px 20px 40px;line-height:1.55;font-size:14px}
h1{font-size:22px;margin:0 0 4px}h2{font-size:18px;margin:28px 0 10px;padding-top:12px;border-top:1px solid var(--border)}
h3{font-size:15px;margin:22px 0 6px}
.sub,.meta,.explain,.none,.chart-desc,.tile-label,.tile-note,figcaption{color:var(--text-secondary)}
.explain{margin:0 0 8px;font-size:13px}.meta{margin:4px 0;font-size:13px}.none{font-size:13px}
code{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:12px}
.tiles{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:8px;margin:8px 0}
.tile{background:var(--surface-1);border:1px solid var(--border);border-radius:8px;padding:8px 10px}
.tile-label{font-size:12px}.tile-value{font-size:20px;font-weight:600}.tile-note{font-size:11px}
.flag{background:var(--surface-1);border:1px solid var(--border);border-radius:8px;padding:8px 10px;margin:8px 0}
.flag-icon{display:inline-block;width:18px;height:18px;border-radius:50%;background:var(--serious);color:#0b0b0b;
 text-align:center;font-weight:700;line-height:18px;margin-right:6px;font-size:12px}
.chart{margin:8px 0 12px;background:var(--surface-1);border:1px solid var(--border);border-radius:8px;padding:8px 10px}
figcaption{display:flex;gap:10px;align-items:baseline;font-size:12px}.chart-title{color:var(--text-primary);font-weight:600;font-size:13px}
.legend{display:flex;flex-wrap:wrap;gap:4px 14px;font-size:12px;color:var(--text-secondary);margin:4px 0 2px}
.legend span{display:inline-flex;align-items:center;gap:5px}
.key-line{display:inline-block;width:14px;height:0;border-top:2px solid;border-radius:1px}
.key-rect{display:inline-block;width:10px;height:10px;border-radius:2px}
.chart-host{position:relative}.chart-host svg{display:block;width:100%;overflow:visible}
.chart-host svg:focus{outline:2px solid var(--s1);outline-offset:2px}
.tick{font-size:11px;fill:var(--text-secondary);font-variant-numeric:tabular-nums}
.reflabel{font-size:10px;fill:var(--text-secondary)}
.tip{position:absolute;pointer-events:none;background:var(--surface-1);border:1px solid var(--border);border-radius:6px;
 box-shadow:0 2px 8px rgba(0,0,0,0.12);padding:6px 8px;font-size:12px;white-space:nowrap;z-index:5;display:none}
.tip-head{color:var(--text-secondary);margin-bottom:2px}.tip-row{display:flex;align-items:center;gap:6px}
.tip-row strong{font-variant-numeric:tabular-nums;color:var(--text-primary)}.tip-row .nm{color:var(--text-secondary)}
.pair{display:grid;grid-template-columns:1fr;gap:0}
.table-wrap{overflow-x:auto}
table{border-collapse:collapse;font-size:12px;margin:6px 0 10px;background:var(--surface-1);font-variant-numeric:tabular-nums}
th,td{border-bottom:1px solid var(--grid);padding:3px 8px;text-align:right;white-space:nowrap}
th{color:var(--text-secondary);font-weight:600;text-align:right}
table.kv td:first-child,table.kv th:first-child,table.events td:nth-child(3),table.events td:nth-child(4),
table.data td:first-child,table.data th:first-child{text-align:left}
table.events td:nth-child(4){white-space:normal}
details.numbers{margin-top:10px}details.numbers summary{cursor:pointer;color:var(--text-secondary);font-size:13px}
footer{margin-top:30px;font-size:12px;color:var(--text-secondary)}
@media print{.viz-root{max-width:none;padding:0}.chart,.tile,table{break-inside:avoid}details.numbers{display:none}}
'''

JS = r'''
(function () {
  'use strict';
  const D = JSON.parse(document.getElementById('report-data').textContent);
  const NS = 'http://www.w3.org/2000/svg';
  const M = { l: 46, r: 12, t: 24, b: 24 };
  function el(tag, attrs, parent) {
    const e = document.createElementNS(NS, tag);
    for (const k in attrs) e.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(e);
    return e;
  }
  function clock(t) { return new Date((t + 9 * 3600) * 1000).toISOString().slice(11, 19); }
  function rel(t, t0) { const d = t - t0; return (d >= 0 ? '+' : '−') + Math.abs(d).toFixed(1) + ' 秒'; }
  function niceNum(x, round) {
    const e = Math.floor(Math.log10(x)), f = x / Math.pow(10, e);
    let nf;
    if (round) nf = f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10;
    else nf = f <= 1 ? 1 : f <= 2 ? 2 : f <= 5 ? 5 : 10;
    return nf * Math.pow(10, e);
  }
  function yScale(lo, hi, n) {
    if (!(hi > lo)) { lo -= 1; hi += 1; }
    const step = niceNum(niceNum(hi - lo, false) / (n - 1), true);
    const a = Math.floor(lo / step) * step, b = Math.ceil(hi / step) * step;
    const ticks = [];
    for (let v = a; v <= b + step * 0.5; v += step) ticks.push(Math.abs(v) < step * 1e-6 ? 0 : v);
    return { lo: a, hi: b, ticks: ticks, step: step };
  }
  function fmtTick(v, step) {
    const nd = step >= 1 ? 0 : Math.min(3, Math.ceil(-Math.log10(step)));
    return (v < 0 ? '−' : '') + Math.abs(v).toFixed(nd);
  }
  const TSTEPS = [1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600];
  function timeTicks(x0, x1, px) {
    let step = TSTEPS[TSTEPS.length - 1];
    for (const s of TSTEPS) { if ((px / ((x1 - x0) / s)) >= 72) { step = s; break; } }
    const out = [];
    for (let t = Math.ceil((x0 + 9 * 3600) / step) * step - 9 * 3600; t <= x1; t += step) out.push(t);
    return { ticks: out, step: step };
  }
  function legend(host, items, rect) {
    const lg = document.createElement('div');
    lg.className = 'legend';
    for (const it of items) {
      const sp = document.createElement('span');
      const k = document.createElement('i');
      k.className = rect ? 'key-rect' : 'key-line';
      if (rect) k.style.background = 'var(--s' + it.slot + ')'; else k.style.borderColor = 'var(--s' + it.slot + ')';
      sp.appendChild(k);
      sp.appendChild(document.createTextNode(it.name));
      lg.appendChild(sp);
    }
    host.appendChild(lg);
  }
  function tipRow(tip, slot, value, name, rect) {
    const row = document.createElement('div');
    row.className = 'tip-row';
    const k = document.createElement('i');
    k.className = 'key-line';
    k.style.borderColor = 'var(--s' + slot + ')';
    if (rect) { k.className = 'key-rect'; k.style.background = 'var(--s' + slot + ')'; }
    const v = document.createElement('strong');
    v.textContent = value;
    const n = document.createElement('span');
    n.className = 'nm';
    n.textContent = name;
    row.appendChild(k); row.appendChild(v); row.appendChild(n);
    tip.appendChild(row);
  }
  function placeTip(host, tip, x, y) {
    tip.style.display = 'block';
    const w = tip.offsetWidth, W = host.clientWidth;
    let left = x + 14;
    if (left + w > W) left = x - 14 - w;
    tip.style.left = Math.max(0, left) + 'px';
    tip.style.top = Math.max(0, y - 10) + 'px';
  }
  function frame(host, spec, yr, plotH) {
    const W = Math.max(320, host.clientWidth);
    const H = M.t + plotH + M.b;
    const svg = el('svg', { viewBox: '0 0 ' + W + ' ' + H, height: H, role: 'img', tabindex: 0 }, host);
    const pw = W - M.l - M.r;
    const X = (t) => M.l + (t - spec.x0) / (spec.x1 - spec.x0) * pw;
    const Y = (v) => M.t + (1 - (v - yr.lo) / (yr.hi - yr.lo)) * plotH;
    for (const v of yr.ticks) {
      el('line', { x1: M.l, x2: W - M.r, y1: Y(v), y2: Y(v), stroke: v === 0 ? 'var(--axis)' : 'var(--grid)', 'stroke-width': 1 }, svg);
      const tx = el('text', { x: M.l - 6, y: Y(v) + 4, 'text-anchor': 'end', class: 'tick' }, svg);
      tx.textContent = fmtTick(v, yr.step);
    }
    el('line', { x1: M.l, x2: W - M.r, y1: M.t + plotH, y2: M.t + plotH, stroke: 'var(--axis)', 'stroke-width': 1 }, svg);
    const tt = timeTicks(spec.x0, spec.x1, pw);
    for (const t of tt.ticks) {
      const tx = el('text', { x: X(t), y: M.t + plotH + 16, 'text-anchor': 'middle', class: 'tick' }, svg);
      tx.textContent = tt.step >= 60 ? clock(t).slice(0, 5) : clock(t);
    }
    const ux = el('text', { x: M.l - 6, y: M.t - 10, 'text-anchor': 'end', class: 'tick' }, svg);
    ux.textContent = spec.unit;
    return { svg: svg, W: W, H: H, pw: pw, X: X, Y: Y, plotH: plotH };
  }
  function drawSpans(f, spec) {
    for (const s of (spec.spans || [])) {
      const a = Math.max(spec.x0, s.t0), b = Math.min(spec.x1, s.t1);
      if (!(b > a)) continue;
      const x = f.X(a), w = Math.max(2, f.X(b) - x);
      el('rect', { x: x, y: M.t, width: w, height: f.plotH, fill: 'var(--span-fill)' }, f.svg);
      if (w > 56) {
        const tx = el('text', { x: x + 3, y: M.t + 11, class: 'reflabel' }, f.svg);
        tx.textContent = s.label;
      }
    }
  }
  function drawRefs(f, spec) {
    const refs = (spec.refs || []).filter(r => r.t >= spec.x0 && r.t <= spec.x1).sort((a, b) => a.t - b.t);
    const rowEnd = [-1e9, -1e9];
    for (const r of refs) {
      const x = f.X(r.t);
      el('line', { x1: x, x2: x, y1: M.t, y2: M.t + f.plotH, stroke: 'var(--text-secondary)', 'stroke-width': 1.5,
                   'stroke-dasharray': '6 4' }, f.svg);
      const w = r.label.length * 10 + 6;
      for (let row = 0; row < 2; row++) {
        if (x - w / 2 > rowEnd[row] + 4) {
          const tx = el('text', { x: x, y: row === 0 ? M.t - 4 : M.t - 14, 'text-anchor': 'middle', class: 'reflabel' }, f.svg);
          tx.textContent = r.label;
          rowEnd[row] = x + w / 2;
          break;
        }
      }
    }
  }
  function nearest(T, t) {
    let lo = 0, hi = T.length - 1;
    if (hi < 0) return -1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (T[mid] < t) lo = mid; else hi = mid; }
    return Math.abs(T[lo] - t) <= Math.abs(T[hi] - t) ? lo : hi;
  }
  function drawLine(host, spec) {
    const ser = spec.series.filter(s => s.pts.length);
    legend(host, spec.series, false);
    let lo = Infinity, hi = -Infinity;
    for (const s of ser) for (const p of s.pts) { if (p[1] < lo) lo = p[1]; if (p[1] > hi) hi = p[1]; }
    if (!isFinite(lo)) { lo = 0; hi = 1; }
    if (spec.zero) { lo = Math.min(lo, 0); hi = Math.max(hi, 0); }
    const pad = (hi - lo) * 0.06 || 0.5;
    const yr = yScale(lo - (lo < 0 || !spec.zero ? pad : 0), hi + pad, 5);
    const f = frame(host, spec, yr, spec.h || 150);
    drawSpans(f, spec);
    drawRefs(f, spec);
    for (const s of ser) {
      let d = '', prev = null;
      for (const p of s.pts) {
        const cmd = (prev === null || p[0] - prev > (spec.gap || 2.5)) ? 'M' : 'L';
        d += cmd + f.X(p[0]).toFixed(1) + ' ' + f.Y(p[1]).toFixed(1);
        prev = p[0];
      }
      el('path', { d: d, fill: 'none', stroke: 'var(--s' + s.slot + ')', 'stroke-width': 2,
                   'stroke-linejoin': 'round', 'stroke-linecap': 'round' }, f.svg);
    }
    const names = spec.series.map(s => s.name).join('・');
    f.svg.setAttribute('aria-label', names + '（' + spec.unit + '）の時系列。数値は下の表');
    if (!ser.length) {
      const tx = el('text', { x: M.l + f.pw / 2, y: M.t + f.plotH / 2, 'text-anchor': 'middle', class: 'tick' }, f.svg);
      tx.textContent = 'この範囲に値が無い';
      return;
    }
    const cross = el('line', { y1: M.t, y2: M.t + f.plotH, stroke: 'var(--text-secondary)', 'stroke-width': 1, visibility: 'hidden' }, f.svg);
    const dots = ser.map(s => el('circle', { r: 4, fill: 'var(--s' + s.slot + ')', stroke: 'var(--surface-1)', 'stroke-width': 2,
                                             visibility: 'hidden' }, f.svg));
    const Ts = ser.map(s => s.pts.map(p => p[0]));
    const tip = document.createElement('div');
    tip.className = 'tip';
    host.appendChild(tip);
    const prim = Ts.reduce((a, b) => (b.length > a.length ? b : a), Ts[0]);
    let cur = -1;
    function show(t) {
      let best = null;
      for (const T of Ts) { const i = nearest(T, t); if (i >= 0 && (best === null || Math.abs(T[i] - t) < Math.abs(best - t))) best = T[i]; }
      if (best === null) return;
      const x = f.X(best);
      cross.setAttribute('x1', x); cross.setAttribute('x2', x); cross.setAttribute('visibility', 'visible');
      tip.textContent = '';
      const head = document.createElement('div');
      head.className = 'tip-head';
      head.textContent = clock(best) + ' JST（発進 ' + rel(best, spec.t0) + '）';
      tip.appendChild(head);
      ser.forEach((s, k) => {
        const i = nearest(Ts[k], best);
        const ok = i >= 0 && Math.abs(Ts[k][i] - best) <= 1.0;
        if (ok) {
          dots[k].setAttribute('cx', f.X(s.pts[i][0])); dots[k].setAttribute('cy', f.Y(s.pts[i][1]));
          dots[k].setAttribute('visibility', 'visible');
        } else dots[k].setAttribute('visibility', 'hidden');
        tipRow(tip, s.slot, ok ? s.pts[i][1].toFixed(spec.unit === '°' ? 1 : 2) + ' ' + spec.unit : '—', s.name, false);
      });
      placeTip(host, tip, x, M.t);
    }
    function hide() { cross.setAttribute('visibility', 'hidden'); dots.forEach(d => d.setAttribute('visibility', 'hidden')); tip.style.display = 'none'; }
    f.svg.addEventListener('pointermove', (ev) => {
      const r = f.svg.getBoundingClientRect();
      const x = (ev.clientX - r.left) * (f.W / r.width);
      const t = spec.x0 + (x - M.l) / f.pw * (spec.x1 - spec.x0);
      show(Math.max(spec.x0, Math.min(spec.x1, t)));
    });
    f.svg.addEventListener('pointerleave', hide);
    f.svg.addEventListener('blur', hide);
    f.svg.addEventListener('keydown', (ev) => {
      if (ev.key !== 'ArrowLeft' && ev.key !== 'ArrowRight') return;
      ev.preventDefault();
      if (cur < 0) cur = nearest(prim, spec.t0);
      cur = Math.max(0, Math.min(prim.length - 1, cur + (ev.key === 'ArrowRight' ? 1 : -1) * (ev.shiftKey ? 20 : 1)));
      show(prim[cur]);
    });
  }
  function drawStack(host, spec) {
    legend(host, spec.cats, true);
    let mx = 10;
    for (const c of spec.cols) { const s = c.vals.reduce((a, b) => a + b, 0); if (s > mx) mx = s; }
    const yr = yScale(0, mx, 5);
    const f = frame(host, spec, yr, spec.h || 130);
    drawRefs(f, spec);
    f.svg.setAttribute('aria-label', '毎分の vsi gnss の積み上げ。数値は下の表');
    const tip = document.createElement('div');
    tip.className = 'tip';
    host.appendChild(tip);
    if (!spec.cols.length) {
      const tx = el('text', { x: M.l + f.pw / 2, y: M.t + f.plotH / 2, 'text-anchor': 'middle', class: 'tick' }, f.svg);
      tx.textContent = 'この範囲に vsi gnss の行が無い';
      return;
    }
    for (const c of spec.cols) {
      const a = Math.max(spec.x0, c.t0), b = Math.min(spec.x1, c.t1);
      if (!(b > a)) continue;
      const slotW = f.X(b) - f.X(a);
      const bw = Math.max(3, Math.min(24, slotW - 6));
      const cx = (f.X(a) + f.X(b)) / 2;
      const g = el('g', {}, f.svg);
      let base = 0;
      const nz = c.vals.map((v, i) => [v, i]).filter(p => p[0] > 0);
      nz.forEach((p, j) => {
        const v = p[0], i = p[1];
        const y0 = f.Y(base), y1 = f.Y(base + v);
        const top = j === nz.length - 1;
        const h = Math.max(1, (y0 - y1) - (top ? 0 : 2));
        const x = cx - bw / 2, yt = y0 - h;
        const r = top ? Math.min(4, h, bw / 2) : 0;
        const d = 'M' + x + ' ' + y0 + 'V' + (yt + r) + (r ? 'Q' + x + ' ' + yt + ' ' + (x + r) + ' ' + yt : '') +
                  'H' + (x + bw - r) + (r ? 'Q' + (x + bw) + ' ' + yt + ' ' + (x + bw) + ' ' + (yt + r) : '') + 'V' + y0 + 'Z';
        el('path', { d: d, fill: 'var(--s' + spec.cats[i].slot + ')' }, g);
        base += v;
      });
      const hit = el('rect', { x: f.X(a), y: M.t, width: Math.max(1, slotW), height: f.plotH, fill: 'transparent', tabindex: 0,
                               'aria-label': clock(c.t0) + '〜' + clock(c.t1) + ' ' + spec.cats.map((k, i) => k.name + ' ' + c.vals[i]).join('、') }, f.svg);
      const show = () => {
        g.setAttribute('opacity', 0.75);
        tip.textContent = '';
        const head = document.createElement('div');
        head.className = 'tip-head';
        head.textContent = clock(c.t0) + '〜' + clock(c.t1) + ' JST' + (c.partial ? '（区間の端）' : '');
        tip.appendChild(head);
        spec.cats.forEach((k, i) => tipRow(tip, k.slot, String(c.vals[i]), k.name, true));
        for (const e of c.extra) {
          const row = document.createElement('div');
          row.className = 'tip-row';
          const v = document.createElement('strong'); v.textContent = e[1] === null ? '—' : String(e[1]);
          const n = document.createElement('span'); n.className = 'nm'; n.textContent = e[0];
          row.appendChild(v); row.appendChild(n); tip.appendChild(row);
        }
        placeTip(host, tip, cx, M.t);
      };
      const hide = () => { g.removeAttribute('opacity'); tip.style.display = 'none'; };
      hit.addEventListener('pointerenter', show);
      hit.addEventListener('pointerleave', hide);
      hit.addEventListener('focus', show);
      hit.addEventListener('blur', hide);
    }
  }
  function render() {
    document.querySelectorAll('[data-chart]').forEach((host) => {
      const spec = D.charts[host.dataset.chart];
      host.textContent = '';
      if (!spec) return;
      if (spec.type === 'stack') drawStack(host, spec); else drawLine(host, spec);
    });
  }
  render();
  let rt = null, lastW = document.documentElement.clientWidth;
  window.addEventListener('resize', () => {
    if (document.documentElement.clientWidth === lastW) return;
    lastW = document.documentElement.clientWidth;
    clearTimeout(rt); rt = setTimeout(render, 150);
  });
  window.addEventListener('beforeprint', render);
})();
'''


def build_html(csv_path, log_path, rows, analyses, ev, note_lines):
    charts = {}
    sections = []
    for k, a in enumerate(analyses):
        charts.update(build_charts(k, a, rows))
        sections.append(section_html(k, a, rows))
    data = json.dumps({'charts': charts}, ensure_ascii=False, separators=(',', ':')).replace('</', '<\\/')
    created = datetime.now(JST).strftime('%Y-%m-%d %H:%M')
    span = f"{clock(rows[0]['t'])}〜{clock(rows[-1]['t'])} JST" if rows else ''
    day = datetime.fromtimestamp(rows[0]['t'], JST).strftime('%Y-%m-%d') if rows else ''
    toc = ''.join(f'<li><a href="#seg{k}">区間 {k + 1}: {esc(clock(a["t0"]))}〜{esc(clock(a["t1"]))}（{esc(fmt_dur(a["t1"] - a["t0"]))}・'
                  f'{a["dist"] / 1000:.2f} km）</a></li>' for k, a in enumerate(analyses))
    notes = ''.join(f'<p class="meta">{esc(n)}</p>' for n in note_lines)
    return f'''<!DOCTYPE html>
<html lang="ja"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>飛行のあとのレポート — {esc(os.path.basename(csv_path))}</title><style>{CSS}</style></head>
<body><main class="viz-root">
<header><h1>飛行のあとのレポート</h1>
<p class="sub">{esc(day)} ・ CSV <code>{esc(os.path.basename(csv_path))}</code>（{esc(span)}）・ <code>{esc(os.path.basename(log_path) if log_path else 'log.txt なし')}</code> ・ 作成 {esc(created)}</p>
{notes}
<ol class="toc">{toc}</ol></header>
{''.join(sections)}
<footer>tools/flight_report/flight_report.py が作成。動いた区間は対地 {SEG_MOVE_MPS:.0f} m/s 以上が {SEG_MIN_MOVE_S:.0f} 秒続いた所を、{SEG_EDGE_MPS:.0f} m/s を切るまで伸ばしたもの。
log.txt の出来事の時刻は ±1 秒。図は線にポインターを当てると値が出る（キーボードでは図を選んで ← →）。</footer>
<script type="application/json" id="report-data">{data}</script>
<script>{JS}</script>
</main></body></html>
'''


# ============================================================
#  入口
# ============================================================
def resolve_inputs(path, csv_args):
    """フォルダか log.txt を受けて (log.txt のパス or None, [CSV のパス]) を返す。"""
    if os.path.isdir(path):
        folder = path
        log_path = os.path.join(folder, 'log.txt')
        if not os.path.exists(log_path):
            log_path = None
    else:
        folder = os.path.dirname(os.path.abspath(path))
        log_path = path
    if csv_args:
        csvs = [c if os.path.isabs(c) or os.path.exists(c) else os.path.join(folder, c) for c in csv_args]
    else:
        ddir = os.path.join(folder, 'data')
        csvs = sorted(os.path.join(ddir, n) for n in os.listdir(ddir) if n.lower().endswith('.csv')) if os.path.isdir(ddir) else []
    return folder, log_path, csvs


def make_report(csv_path, log_text, log_path, min_sec):
    rows = read_flight_csv(csv_path)
    if not rows:
        return None, 'CSV に時刻の読める行が無い'
    segs = find_segments(rows, min_sec)
    if not segs:
        return None, f'動いた区間（{min_sec:.0f} 秒以上）が無い'
    sessions = parse_log(log_text) if log_text else []
    ev = collect_events(sessions)
    analyses = [analyze_segment(s, rows, ev) for s in segs]
    notes = []
    if log_text is None:
        notes.append('log.txt が無いので、CSV の図だけ出す（GNSS の上下速度・加速度のガード・ESKF の行は出せない）。')
    elif ev['n_timed'] < ev['n_sessions']:
        notes.append(f"log.txt の起動 {ev['n_sessions']} 回のうち、GNSS TIME の行が無い {ev['n_sessions'] - ev['n_timed']} 回は時刻が分からないので使っていない。")
    return build_html(csv_path, log_path, rows, analyses, ev, notes), f'{len(segs)} 区間'


def main(argv=None):
    ap = argparse.ArgumentParser(description='飛行のあとのレポート（log.txt と飛行 CSV → 1 枚の HTML）')
    ap.add_argument('path', help='SD をコピーしたフォルダ（log.txt と data/ がある所）か log.txt')
    ap.add_argument('--csv', nargs='*', help='使う飛行 CSV（既定: data/ の全部）')
    ap.add_argument('-o', '--out', help='出力先のフォルダ（既定: <フォルダ>/analysis）')
    ap.add_argument('--min-sec', type=float, default=SEG_MIN_S, help=f'区間の最短の長さ [s]（既定 {SEG_MIN_S:.0f}）')
    args = ap.parse_args(argv)

    folder, log_path, csvs = resolve_inputs(args.path, args.csv)
    if not csvs:
        print('飛行 CSV が見つからない（data/ か --csv で渡す）', file=sys.stderr)
        return 1
    log_text = None
    if log_path:
        with open(log_path, encoding='utf-8', errors='replace') as f:
            log_text = f.read()
    else:
        print('注意: log.txt が見つからない。CSV の図だけ出す。', file=sys.stderr)
    out_dir = args.out or os.path.join(folder, 'analysis')
    made = 0
    for c in csvs:
        doc, what = make_report(c, log_text, log_path, args.min_sec)
        name = os.path.basename(c)
        if doc is None:
            print(f'{name}: 飛ばした（{what}）')
            continue
        os.makedirs(out_dir, exist_ok=True)
        out = os.path.join(out_dir, 'flight_report_' + os.path.splitext(name)[0] + '.html')
        with open(out, 'w', encoding='utf-8') as f:
            f.write(doc)
        print(f'{name}: {what} → {out}')
        made += 1
    return 0 if made else 2


if __name__ == '__main__':
    sys.exit(main())
