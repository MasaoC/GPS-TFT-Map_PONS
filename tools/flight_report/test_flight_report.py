#!/usr/bin/env python3
# ============================================================
# File    : tools/flight_report/test_flight_report.py
# Project : PONS v7.1 / v7.2
# Role    : flight_report.py の試験。作った log.txt と飛行 CSV で、起動の分け方・時刻の合わせ方（GNSS TIME と JST）・
#           動いた区間・毎分の vsi gnss（consist の無い古い行も）・加速度のガードの対・発進に効く方位の確定・
#           区間の中の起動し直し・HTML の出力を確かめる。
# Author  : MasaoC (@masao_mobile)
# Updated : 2026/12/20
# ============================================================
# 使い方: python3 tools/flight_report/test_flight_report.py（check_release.py からも回る）
import os
import sys
import tempfile
import unittest
from datetime import datetime, timezone

sys.dont_write_bytecode = True      # tools/ に __pycache__ を残さない（Arduino がビルドのたびに写す）
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flight_report as fr  # noqa: E402

# 起動 B の起動からの 0 秒 = 2026-12-20 01:00:00 UTC = 10:00:00 JST
BASE_B = datetime(2026, 12, 20, 1, 0, 0, tzinfo=timezone.utc).timestamp()

LOG = '\n'.join([
    # 起動 A: GNSS TIME が無いので使わない（毎分の行の HH:MM JST だけでは日付が分からない）
    '1:SD INIT ok',
    '2:BOOT PONS 1.22 build 20261212 board=Version 7.1 imu=SCH16T',
    '40:vsi gnss used=1 sats=0 sacc=0 vacc=0 innov=0 consist=0 rescued=0',
    '60:volt=4.00V usb=0 vbus=0.03V bl=22% 10:01 JST',
    # 起動 B
    '1:SD INIT ok',
    '2:BOOT PONS 1.23 build 20261216 board=Version 7.1 imu=SCH16T',
    '5:GNSS TIME: 2026-12-20 01:00:05 UTC',
    '20:ESKF YAW INIT: 2D corr mag=90 coh=0.980 corr-trk=+2.0 deg sigma=6.0 deg gs=3.1 bias learned (Pbg 0.02)',
    '30:ESKF YAW INIT: 2D corr mag=100 coh=0.990 corr-trk=+1.0 deg sigma=5.0 deg gs=3.0 bias learned (Pbg 0.02)',
    '58:ESKF ACCEL: start detected (accel), undid 1.3 deg of leveling (last 1.5s) gs=0.2',
    '60:vsi gnss used=100 sats=0 sacc=10 vacc=0 innov=5 consist=3 rescued=2',
    '100:VARIO: IMU accel ignored (a=-7.0 lp=-2.3 m/s2, bias +0.01 kept) -> baro only, +2',
    '112:VARIO: IMU accel back after 12.5s',
    '120:vsi gnss used=110 sats=0 sacc=0 vacc=0 innov=10 consist=4 rescued=1',
    '150:VARIO: IMU accel ignored (a=+9.0 lp=+3.1 m/s2, bias -0.02 kept) -> baro only, +0',
    '160:VARIO: IMU accel ignored (a=-8.0 lp=-2.0 m/s2, bias -0.02 kept) -> baro only, +1',
    '180:vsi gnss used=90 sats=1 sacc=2 vacc=3 innov=4',          # consist・rescued の無い古い形
    # 起動 C: 区間の途中で起動し直した（B の 181 秒）。ここの方位の確定は区間 1 の発進には効かない
    '1:SD INIT ok',
    '2:BOOT PONS 1.23 build 20261216 board=Version 7.1 imu=SCH16T',
    '8:GNSS TIME: 2026-12-20 01:03:08 UTC',
    '10:ESKF YAW INIT: track (low mag) mag=5 coh=0.100 corr-trk=+0.0 deg sigma=20.0 deg gs=4.0 bias not learned (Pbg 0.3)',
]) + '\n'

CSV_HEAD = ('latitude,longitude,gs,TrueTrack,GNSS_Altitude,KF_Altitude,KF_Vspeed,pressure,voltage,numsat,date,time,lux,'
            'backlight,roll,pitch,yaw,pitch_avg,roll_trim,yaw_acc95,wind_mps,wind_dir,tas_mps,hdr,alpha_avg')


def make_csv():
    """B の 40〜230 秒を 2 Hz で。対地は 60〜61 秒 2.5、61〜200 秒 5.0、ほかは 0（200 秒からは 0.5）。"""
    lines = [CSV_HEAD]
    s = 40.0
    while s <= 230.0:
        gs = 0.0 if s < 60 else 2.5 if s < 61 else 5.0 if s < 200 else 0.5
        pitch = 1.0 if s < 60 else 3.0 if s < 70 else 2.0
        t = datetime.fromtimestamp(BASE_B + s, fr.JST)
        lat = 35.0 + (s - 40) * 1e-5
        galt = 100.0 + 0.1 * (s - 40)
        lines.append(f'{lat:.6f},136.000000,{gs:.1f},90.0,{galt:.1f},{galt:.1f},0.10,1000.0,4.00,20,'
                     f'{t:%Y-%m-%d},{t:%H:%M:%S}.{int(round((s % 1) * 100)):02d},10,22,0.0,{pitch:.2f},90.0,,0.00,,'
                     f',,7.5,0,')
        s += 0.5
    return '\n'.join(lines) + '\n'


class TestParse(unittest.TestCase):
    def test_fnum_blank_is_none(self):
        self.assertIsNone(fr.fnum(''))
        self.assertIsNone(fr.fnum('  '))
        self.assertIsNone(fr.fnum('nan'))
        self.assertIsNone(fr.fnum('abc'))
        self.assertEqual(fr.fnum('0'), 0.0)
        self.assertEqual(fr.fnum('-1.5'), -1.5)

    def test_csv_time_is_jst(self):
        t = fr.parse_jst('2026-12-20', '10:00:00.50')
        self.assertAlmostEqual(t, BASE_B + 0.5, places=6)
        self.assertIsNone(fr.parse_jst('2000-01-01', '00:00:00.00'))     # 時刻の取れていない行
        self.assertIsNone(fr.parse_jst('', ''))

    def test_sessions_and_base(self):
        ss = fr.parse_log(LOG)
        self.assertEqual(len(ss), 3)
        self.assertIsNone(ss[0]['base_utc'])
        self.assertAlmostEqual(ss[1]['base_utc'], BASE_B)
        self.assertAlmostEqual(ss[2]['base_utc'], BASE_B + 180)
        self.assertEqual((ss[1]['ver'], ss[1]['build']), ('1.23', '20261216'))

    def test_session_split_on_second_boot_without_uptime_going_back(self):
        # 1 秒で起動し直すと行頭の秒は戻らない。2 回目の SD INIT / BOOT PONS（2 秒以内）で分ける（logview.js と同じ）
        ss = fr.parse_log('0:SD INIT a\n1:BOOT PONS 1.23 build 1\n1:SD INIT b\n2:BOOT PONS 1.23 build 1\n')
        self.assertEqual(len(ss), 2)

    def test_events(self):
        ev = fr.collect_events(fr.parse_log(LOG))
        self.assertEqual((ev['n_sessions'], ev['n_timed']), (3, 2))
        self.assertEqual([round(v['t'] - BASE_B) for v in ev['vsi']], [60, 120, 180])   # 起動 A の 40 秒は使わない
        old = ev['vsi'][2]
        self.assertIsNone(old['consist'])
        self.assertIsNone(old['rescued'])
        self.assertEqual((old['used'], old['sats'], old['sacc'], old['vacc'], old['innov']), (90, 1, 2, 3, 4))
        acc = ev['acc']
        self.assertEqual(len(acc), 3)
        self.assertAlmostEqual(acc[0]['t0'] - BASE_B, 100)
        self.assertAlmostEqual(acc[0]['t1'] - BASE_B, 112.5)
        self.assertEqual(acc[0]['skipped'], 2)
        self.assertIsNone(acc[1]['t1'])          # 戻りの行が無いまま次の行
        self.assertIsNone(acc[2]['t1'])          # 戻りの行が無いまま起動が終わった
        self.assertEqual(len(ev['applies']), 0)


class TestSegment(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.csv = os.path.join(cls.tmp.name, 'data', '2026-12-20_1000.csv')
        os.makedirs(os.path.dirname(cls.csv))
        with open(cls.csv, 'w', encoding='utf-8') as f:
            f.write(make_csv())
        with open(os.path.join(cls.tmp.name, 'log.txt'), 'w', encoding='utf-8') as f:
            f.write(LOG)
        cls.rows = fr.read_flight_csv(cls.csv)
        cls.ev = fr.collect_events(fr.parse_log(LOG))
        cls.segs = fr.find_segments(cls.rows)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_rows(self):
        r = self.rows[0]
        self.assertAlmostEqual(r['t'] - BASE_B, 40.0)
        self.assertIsNone(r['pavg'])             # 空欄は 0 にしない
        self.assertIsNone(r['yacc'])
        self.assertAlmostEqual(r['ias'], 7.5)
        mid = next(x for x in self.rows if abs(x['t'] - BASE_B - 100) < 0.01)
        self.assertAlmostEqual(mid['gvs'], 0.1, places=3)

    def test_segment_edges(self):
        self.assertEqual(len(self.segs), 1)
        t0, t1, _, _ = self.segs[0]
        self.assertAlmostEqual(t0 - BASE_B, 60.0)      # 3 m/s の手前の 2.5 m/s まで伸ばす
        self.assertAlmostEqual(t1 - BASE_B, 199.5)
        self.assertEqual(fr.find_segments(self.rows, min_s=200), [])

    def test_short_stop_is_merged(self):
        rows = [dict(r) for r in self.rows]
        for r in rows:
            if 100 <= r['t'] - BASE_B < 105:          # 5 秒止まっても 1 区間
                r['gs'] = 0.0
        self.assertEqual(len(fr.find_segments(rows)), 1)
        for r in rows:
            if 100 <= r['t'] - BASE_B < 115:          # 15 秒止まったら 2 区間
                r['gs'] = 0.0
        self.assertEqual(len(fr.find_segments(rows)), 2)

    def test_analyze(self):
        a = fr.analyze_segment(self.segs[0], self.rows, self.ev)
        # 区間に重なる毎分の行は 120（60〜120 秒）と 180（120〜180 秒）。60 の行（0〜60 秒）は区間の外で、図だけに出す
        self.assertEqual([round(v['t'] - BASE_B) for v in a['vsi_flight']], [120, 180])
        self.assertEqual([round(v['t'] - BASE_B) for v in a['vsi_win']], [60, 120, 180])
        tot = a['vsi_tot']
        self.assertEqual((tot['used'], tot['innov'], tot['consist'], tot['rescued']), (200, 14, 4, 1))
        self.assertEqual(a['vsi_all'], (110 + 10 + 4) + (90 + 1 + 2 + 3 + 4))
        self.assertEqual(len(a['acc_flight']), 3)
        # 方位の確定: 発進より前の最後（30 秒）。起動 C の確定（B の 190 秒）は別の起動なので使わない
        self.assertAlmostEqual(a['yaw_init']['t'] - BASE_B, 30)
        self.assertIsNone(a['yaw_dropped'])
        self.assertEqual([round(e['t'] - BASE_B) for e in a['accel_starts']], [58])
        self.assertEqual(len(a['reboots']), 1)
        self.assertAlmostEqual(a['reboots'][0]['t0'] - BASE_B, 181)
        tk = a['takeoff']
        self.assertAlmostEqual(tk['pre']['mean'], 1.0)
        self.assertAlmostEqual(tk['first10']['mean'], 3.0)
        self.assertAlmostEqual(tk['next50']['mean'], 2.0)
        self.assertIsNone(tk['pavg_t0'])
        self.assertAlmostEqual(tk['gs10'], 5.0)
        self.assertGreater(a['dist'], 100)

    def test_yaw_dropped_by_gyro_sat(self):
        # 発進より前にジャイロの飽和で方位を捨てたら、それより前の確定は効かない。発進のあとの最初の確定を使う
        log = LOG.replace('58:ESKF ACCEL', '45:ESKF GYRO SAT: 0.02s 5 samples >= 300 deg/s -> heading dropped '
                          '(re-set on next takeoff run), tilt uncertainty widened, velocity from next GNSS\n'
                          '65:ESKF YAW INIT: 2D corr mag=80 coh=0.950 corr-trk=+3.0 deg sigma=7.0 deg gs=5.0 bias learned (Pbg 0.02)\n'
                          '58:ESKF ACCEL')
        ev = fr.collect_events(fr.parse_log(log))
        a = fr.analyze_segment(self.segs[0], self.rows, ev)
        self.assertAlmostEqual(a['yaw_init']['t'] - BASE_B, 65)
        self.assertAlmostEqual(a['yaw_dropped'] - BASE_B, 45)
        # 方位の決まる前の飽和（yaw was not set）は捨てたことにしない
        log2 = log.replace('heading dropped (re-set on next takeoff run)', 'yaw was not set')
        a2 = fr.analyze_segment(self.segs[0], self.rows, fr.collect_events(fr.parse_log(log2)))
        self.assertAlmostEqual(a2['yaw_init']['t'] - BASE_B, 30)
        self.assertIsNone(a2['yaw_dropped'])

    def test_html_and_main(self):
        doc, what = fr.make_report(self.csv, LOG, 'log.txt', fr.SEG_MIN_S)
        self.assertEqual(what, '1 区間')
        self.assertIn('区間 1: 10:01:00〜10:03:19 JST', doc)
        self.assertIn('区間の中で起動し直している', doc)
        self.assertIn('GNSS TIME の行が無い 1 回', doc)
        self.assertIn('戻りの行なし', doc)
        data = doc.split('id="report-data">', 1)[1].split('</script>', 1)[0]
        self.assertNotIn('</', data)             # JSON の中に </script> を作らない
        out = os.path.join(self.tmp.name, 'out')
        self.assertEqual(fr.main([self.tmp.name, '-o', out]), 0)
        self.assertTrue(os.path.exists(os.path.join(out, 'flight_report_2026-12-20_1000.html')))

    def test_without_log(self):
        doc, _ = fr.make_report(self.csv, None, None, fr.SEG_MIN_S)
        self.assertIn('log.txt が無いので', doc)
        self.assertIn('log.txt にこの時間の起動が無い', doc)


if __name__ == '__main__':
    unittest.main(verbosity=1)
