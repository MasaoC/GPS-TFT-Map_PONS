#!/usr/bin/env python3
# ============================================================
# File    : tools/repons/test/run_analysis_tests.py
# Project : PONS v7.1 / v7.2 Re:PONS
# Role    : Re:PONS の「機体を調べる」の計算の試験（docs/pons_repons_analysis_plan.md）。jsc で回す。
#             analysis_lateral_test.js: ダッチロールを速さごとに（周期・速さの区切り・風見が 0 になる速さ・旋回と記録の空きの扱い）
# Author  : MasaoC (@masao_mobile)
# Updated : 2026-12-21
# ============================================================
# 使い方: python3 tools/repons/test/run_analysis_tests.py（check_release.py からも回る）
# ★ jsc（macOS の JavaScriptCore）が無い PC では飛ばす（飛ばしたと書く。run_dest_tests.py と同じ）。
import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPONS = HERE.parent
JSC = '/System/Library/Frameworks/JavaScriptCore.framework/Versions/Current/Helpers/jsc'


def main():
    if not os.path.exists(JSC):
        print('skip: jsc が無い（macOS の JavaScriptCore）。analysis_lateral.js の試験は飛ばした')
        return 0
    with tempfile.TemporaryDirectory() as td:
        pre = Path(td) / 'window.js'
        pre.write_text('var window = this;\n', encoding='utf-8')   # analysis_dsp.js はブラウザの window に載せる
        files = [pre, REPONS / 'analysis_dsp.js', REPONS / 'analysis_lateral.js', HERE / 'analysis_lateral_test.js']
        r = subprocess.run([JSC] + [str(f) for f in files], capture_output=True, text=True, timeout=600)
    out = (r.stdout or '') + (r.stderr or '')
    for line in out.splitlines():
        print(line)
    if r.returncode != 0 or 'ALL PASS' not in out:
        print('NG: analysis_lateral.js の試験が通らない')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
