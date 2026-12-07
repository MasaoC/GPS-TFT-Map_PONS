#!/usr/bin/env python3
# ============================================================
# File    : tools/repons/gen_live_icon.py
# Project : PONS v7.1 / v7.2 Re:PONS
# Role    : ライブ（live.html）をアプリとして入れたとき（PWA）のアイコン live_icon_192.png / live_icon_512.png を作る。
#           紺の角丸の四角に白の「PONS」と赤の「LIVE」。live.webmanifest と live.html の <link rel="icon"> が指す。
# Author  : MasaoC (@masao_mobile)
# Updated : 2026-12-07
# ============================================================
# 使い方: python3 tools/repons/gen_live_icon.py   （Pillow が要る。字は macOS の Helvetica、無ければ DejaVu Sans）
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
NAVY = (29, 42, 87)       # tools/logo.jpeg の紺に近い色
RED = (220, 38, 38)
WHITE = (255, 255, 255)
FONTS = [("/System/Library/Fonts/Helvetica.ttc", 1), ("/System/Library/Fonts/HelveticaNeue.ttc", 1),
         ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 0)]


def font(px):
    for path, idx in FONTS:
        try:
            return ImageFont.truetype(path, px, index=idx)
        except OSError:
            continue
    return ImageFont.load_default()


def centered(d, cx, cy, text, f, fill):
    l, t, r, b = d.textbbox((0, 0), text, font=f)
    d.text((cx - (l + r) / 2, cy - (t + b) / 2), text, font=f, fill=fill)


def make(size):
    s = 4   # 大きく描いて縮める（縁を滑らかに）
    n = size * s
    im = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((0, 0, n - 1, n - 1), radius=int(n * 0.18), fill=NAVY)
    centered(d, n / 2, n * 0.38, "PONS", font(int(n * 0.30)), WHITE)
    bw, bh = n * 0.62, n * 0.24
    x0, y0 = (n - bw) / 2, n * 0.60
    d.rounded_rectangle((x0, y0, x0 + bw, y0 + bh), radius=int(bh * 0.25), fill=RED)
    centered(d, n / 2, y0 + bh / 2, "LIVE", font(int(n * 0.17)), WHITE)
    return im.resize((size, size), Image.LANCZOS)


if __name__ == "__main__":
    for px in (192, 512):
        out = HERE / f"live_icon_{px}.png"
        make(px).save(out, optimize=True)
        print("wrote", out)
