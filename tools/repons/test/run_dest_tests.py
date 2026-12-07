#!/usr/bin/env python3
# ============================================================
# File    : tools/repons/test/run_dest_tests.py
# Project : PONS v7.1 / v7.2 Re:PONS
# Role    : 目的地の一覧（destinations.csv）の編集の試験。Re:PONS の dest_editor.js（jsc）と本体の src/dest_csv_rules.h
#           （tools/destcsv_test の C++）に同じ例を通し、Re:PONS が送る命令を本体の決まりで受けられるかを突き合わせる。
#             1) dest_editor_test.js（行の判定・取得・変更・差分・保存の手順）
#             2) Re:PONS が作った行（CANON）を本体の判定に通し、種類が同じか
#             3) 保存の手順で送った命令（CMD）を本体の決めかけに通し、書く中身が Re:PONS の思うもの（WANT）と同じで READY になるか
#             4) settings_119_test.js（1.19 の本体でも本体設定の取得・保存が通るか）
# Author  : MasaoC (@masao_mobile)
# Updated : 2026-12-07
# ============================================================
# 使い方: python3 tools/repons/test/run_dest_tests.py
# ★ jsc（macOS の JavaScriptCore）が無い PC では JS の側を飛ばす（飛ばしたと書く）。
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPONS = HERE.parent
ROOT = REPONS.parent.parent
CTEST = ROOT / 'tools' / 'destcsv_test'
JSC = '/System/Library/Frameworks/JavaScriptCore.framework/Versions/Current/Helpers/jsc'


def load_vectors():
    out = []
    for line in (CTEST / 'vectors.txt').read_text(encoding='utf-8').split('\n'):
        if line == '' or line.startswith('#'):
            continue
        kind, _, text = line.partition('\t')
        out.append([kind, text])
    return out


def main():
    ok = True
    # C++ を作って単体テスト（vectors.txt も）
    r = subprocess.run(['make', '-s', 'test'], cwd=CTEST, capture_output=True, text=True)
    if r.returncode != 0:
        print('NG: tools/destcsv_test が作れない\n' + r.stdout + r.stderr)
        return 1
    r = subprocess.run(['./test'], cwd=CTEST, capture_output=True, text=True)
    print(r.stdout.strip().splitlines()[-1] if r.stdout.strip() else '(C++ の出力なし)')
    if r.returncode != 0:
        print(r.stdout)
        print('NG: 本体の決まり（C++）の単体テスト')
        return 1

    if not os.path.exists(JSC):
        print('skip: jsc が無い（macOS の JavaScriptCore）。dest_editor.js の試験は飛ばした')
        return 0

    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        vec = td / 'vectors.js'
        vec.write_text('var VECTORS = ' + json.dumps(load_vectors(), ensure_ascii=False) + ';\n', encoding='utf-8')
        # settings_editor.js は読み込みの最後に document.addEventListener を呼ぶ（serial_stubs.js の document には無い）
        pre = td / 'dest_stubs.js'
        pre.write_text('document.addEventListener = function () {};\n', encoding='utf-8')
        files = [HERE / 'serial_stubs.js', REPONS / 'serial.js', pre, REPONS / 'settings_editor.js', REPONS / 'dest_editor.js',
                 vec, HERE / 'dest_editor_test.js']
        r = subprocess.run([JSC] + [str(f) for f in files], capture_output=True, text=True, timeout=600)
        out = (r.stdout or '') + (r.stderr or '')
        lines = out.splitlines()
        for l in lines:
            if l.startswith(('OK', 'NG', 'ALL PASS')) or 'FAILED' in l or 'Exception' in l or 'Error' in l:
                print(l)
        if r.returncode != 0 or 'ALL PASS' not in out:
            print('NG: dest_editor.js の試験が通らない')
            ok = False

        # 2) Re:PONS が作った行を本体の判定に通す
        canon = [l[len('CANON '):] for l in lines if l.startswith('CANON ')]
        cf = td / 'canon.txt'
        cf.write_text(''.join(c.partition('\t')[2] + '\n' for c in canon), encoding='utf-8')
        r = subprocess.run([str(CTEST / 'test'), '--classify', str(cf)], capture_output=True, text=True)
        got = r.stdout.splitlines()
        bad = [(c, g) for c, g in zip(canon, got) if c.partition('\t')[0] != g]
        if len(got) != len(canon) or bad:
            for c, g in bad:
                print(f'NG   Re:PONS の行「{c.partition(chr(9))[2]}」: Re:PONS {c.partition(chr(9))[0]} / 本体 {g}')
            print('NG: Re:PONS が作る行と本体の判定が合わない')
            ok = False
        else:
            print(f'OK   Re:PONS が作る行を本体も同じに判定（{len(canon)} 行）')

        # 3) 保存の手順の命令を本体の決めかけに通す
        cmds = [l[len('CMD '):] for l in lines if l.startswith('CMD ')]
        want = [l[len('WANT '):] for l in lines if l.startswith('WANT ')]
        cmdf = td / 'cmds.txt'
        cmdf.write_text(''.join(c + '\n' for c in cmds), encoding='utf-8')
        r = subprocess.run([str(CTEST / 'test'), '--replay', str(cmdf)], capture_output=True, text=True)
        rep = r.stdout.splitlines()
        stage = next((l[6:] for l in rep if l.startswith('STAGE ')), None)
        content = next((l[8:] for l in rep if l.startswith('CONTENT ')), None)
        if r.returncode != 0 or stage != 'READY' or not want or content != want[0]:
            print('\n'.join(rep[-12:]))
            print(f'NG: 保存の手順を本体が受けない（STAGE {stage}・中身 {"一致" if want and content == want[0] else "不一致"}）')
            ok = False
        else:
            # 本体の返事が Re:PONS の待つ形（送った行をそのまま返す）か
            echo_ok = all(not l.startswith('PONS:SETTINGS_OK,destcsv.line,') or l.split(',', 3)[3] == c.split(':', 2)[2]
                          for l, c in zip([x for x in rep if x.startswith('PONS:')], cmds))
            print(f'OK   保存の手順（{len(cmds)} 命令）を本体が受け、書く中身が一致' + ('' if echo_ok else '（ただし返事の形が違う）'))
            ok = ok and echo_ok

        # 4) 1.19 の本体でも本体設定が使えるか
        r = subprocess.run([JSC] + [str(f) for f in files[:5]] + [str(HERE / 'settings_119_test.js')],
                           capture_output=True, text=True, timeout=600)
        out = (r.stdout or '') + (r.stderr or '')
        for l in out.splitlines():
            if l.startswith('NG') or 'Exception' in l or 'Error' in l:
                print(l)
        if r.returncode != 0 or 'ALL PASS' not in out:
            print('NG: 1.19 の本体で本体設定が通らない')
            ok = False
        else:
            print('OK   1.19 の本体でも本体設定の取得・保存・取り消しが通る')

    print('ALL PASS' if ok else 'FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    try:
        rc = main()
    finally:
        # Arduino IDE はビルドのたびにスケッチのフォルダを丸ごと写すので、作ったバイナリを残さない（check_release.py と同じ）
        subprocess.run(['make', '-s', 'clean'], cwd=CTEST, capture_output=True)
    sys.exit(rc)
