// ============================================================
// File    : tools/repons/live_graph.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : ライブ配信のグラフの窓（live_graph.html）。ライブの窓（live.html の live_graph_link.js）から postMessage で
//           受けた値で、上に G/S・IAS*、下に平均 α・平均 P・γ（= 平均 P − 平均 α）の直近 30 秒を、右から左へ流れるグラフに描く。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-07
// ============================================================
//
// ★ 設計は docs/pons_live_stream_plan.md §10.8。USB は開かない（値はライブの窓からもらうだけ）。
// ★ 判断はしない。灰色にするのは、本体の画面がその数字に横線・灰色の箱を出しているとき（LN の hdr・札・GNSS 無効の印と、
//   LT の IAS* の頭打ちの印）だけ。番号は本体の定義の名前のまま書き、run_live_tests.py が tas.h・display_tft.cpp・
//   display_tft.h と照合する。
// ★ γ は同じフレームの「平均 P − 平均 α」。本体の平均 α が「平均ピッチ − 経路角」（attitude.cpp の alpha_from_pitch_avg()）
//   なので、届いた 2 つの差がそのまま本体の経路角になる（計算し直しではない）。
// ★ 届いた点を直線でつなぐだけで、間を作り物の値で埋めない（設計書 §5.5）。時間の軸だけを毎コマ動かす。
// ★ 右の数字は本体のヘッダーと同じ丸め（G/S は draw_header() の %4.1f、IAS*・角度は 0.1 の位を lround）。
// ★ 線に緑を使わない（OBS のクロマキーで抜けるため）。
// ★ 読み込むときに使うのは live_tft.js（sprintf）だけで、無くても動く（そのときは toFixed）。
(function (global) {
  'use strict';
  const MSG = 'pons-live-graph';     // メッセージの印（live_graph_link.js と同じ。run_live_tests.py が照合する）
  const WINDOW_MS = 30000;            // 横に並べる時間
  const KEEP_MS = 35000;              // 持っておく長さ（左の端から出ていく線のため、幅より少し長く）
  const GAP_MS = 5000;                // これより空いたら線をつながない（NO SIGNAL など）
  const STALE_MS = 5000;              // 右の数字: いちばん新しい点がこれより古ければ「--」
  const ALIVE_MS = 3000;              // ライブの窓から何も来なければ「いる？」（hello）を送る
  const HELLO_MS = 1000;
  const FRAME_MS = 30;                // 描く間隔（1 秒に約 30 回。配信の PC は OBS のエンコードもしているので 60 回は描かない）
  const MAX_PTS = 2000;               // 受け取る点の上限（壊れた・偽のメッセージで固まらないように）

  // 本体の判断の番号（名前も本体と同じ。run_live_tests.py が照合する）
  const HDR_TAS_CLAMP = 3, HDR_TAS_GROUND = 4;                          // tas.h の TasHdr
  const HSTRIKE_YAW_ALIGN = 2, HSTRIKE_NO_GNSS = 3, HSTRIKE_CALIB = 4;  // display_tft.cpp の HdrStrike
  const LIVESCR_GST_INVALID = 0x0040;                                   // display_tft.h

  // 目盛り（平均 α は本体の IAS* の曲線で約 -4.9〜+4.9°（9.9〜5.8 m/s）、平均 P も 0° のまわり）
  const AX_MPS = { min: 2, max: 10, step: 1, label: 2, unit: 'm/s', zero: false };
  const AX_DEG = { min: -6, max: 6, step: 1, label: 2, unit: 'deg', zero: true };
  // 文字は明るい色に黒の縁取り（クロマキーで背景を抜いて動画に重ねても読めるように。2026-12-03、ユーザー。前はグレーで読めなかった）
  const COL = { dim: '#8a8a8a', grid: '#2b2b2b', grid0: '#6a6a6a', axis: '#e6edf3', warn: '#ffb020', halo: '#000000' };
  const SERIES_TOP = [
    { key: 'gs', label: 'G/S', color: '#ffffff', dim: 'gs', fmt: 'gs' },
    { key: 'tas', label: 'IAS*', color: '#ff9a1f', dim: 'tas', fmt: 'tas' },
  ];
  const SERIES_BOT = [
    { key: 'alpha', label: '平均α', color: '#4fc3ff', dim: 'ang', fmt: 'deg' },
    { key: 'pavg', label: '平均P', color: '#d08cff', dim: 'ang', fmt: 'deg' },
    { key: 'gamma', label: 'γ', color: '#ffe14d', dim: 'ang', fmt: 'deg' },
  ];
  const MODE_TAG = { demo: 'DEMO', replay: '記録の再生' };

  // ---- 点 ----
  // 時刻はどれもライブの窓の時計（エポック ms）。offset はライブの窓の時計 − この窓の時計（syncClock）
  const G = { pts: [], frozenAt: null, lastMsgAt: -Infinity, src: null, mode: null, offset: null };
  const numOrNull = (x) => (typeof x === 'number' && Number.isFinite(x)) ? x : null;
  function cleanLn(l) {
    if (!l || typeof l !== 'object') return null;
    const hdr = numOrNull(l.hdr), strike = numOrNull(l.strike), flags = numOrNull(l.flags);
    if (hdr === null || strike === null || flags === null) return null;
    return { hdr, strike, flags };
  }
  function cleanPoint(q) {
    if (!q || typeof q !== 'object') return null;
    const t = numOrNull(q.t);
    if (t === null) return null;
    return {
      t, seq: numOrNull(q.seq), gs: numOrNull(q.gs), tas: numOrNull(q.tas), tasClamp: q.tasClamp === true,
      pavg: numOrNull(q.pavg), alpha: numOrNull(q.alpha), ln: cleanLn(q.ln),
    };
  }
  const cleanMode = (m) => (m === 'live' || m === 'demo' || m === 'replay') ? m : null;
  function addPoint(p) {
    const a = G.pts;
    let i = a.length;
    while (i > 0 && a[i - 1].t > p.t) i--;   // ふつうは末尾（届いた順）
    a.splice(i, 0, p);
    if (a.length > MAX_PTS) a.splice(0, a.length - MAX_PTS);
  }
  function trim(now) {
    const lim = now - KEEP_MS;
    let i = 0;
    while (i < G.pts.length && G.pts[i].t < lim) i++;
    if (i) G.pts.splice(0, i);
  }
  function attachLn(seq, t, ln) {
    for (let i = G.pts.length - 1; i >= 0 && i >= G.pts.length - 8; i--) {
      const p = G.pts[i];
      if (p.seq === seq && p.t === t) { p.ln = ln; return true; }
    }
    return false;
  }
  // ライブの窓からのメッセージ。正しい形なら true（そのときだけ「つながっている」に数える）。now はグラフの時計（エポック ms）
  function handle(d, now) {
    if (!d || typeof d !== 'object' || d.k !== MSG) return false;
    switch (d.type) {
      case 'pt': {
        const p = cleanPoint(d.p);
        if (!p) return false;
        addPoint(p);
        trim(G.frozenAt !== null ? G.frozenAt : now);
        const m = cleanMode(d.mode);
        if (m) G.mode = m;
        return true;
      }
      case 'ln': {
        const ln = cleanLn(d.ln), seq = numOrNull(d.seq), t = numOrNull(d.t);
        if (!ln || seq === null || t === null) return false;
        attachLn(seq, t, ln);
        return true;
      }
      case 'hist': {
        // つながり直した（グラフの窓を開いた・読み直した、ライブの窓を読み直した・開き直した）。ライブの窓がためている分で置き換える
        const arr = Array.isArray(d.pts) ? d.pts.slice(-MAX_PTS) : [];
        G.pts = arr.map(cleanPoint).filter(Boolean).sort((a, b) => a.t - b.t);
        G.frozenAt = (d.paused === true) ? numOrNull(d.at) : null;
        G.mode = cleanMode(d.mode);
        trim(G.frozenAt !== null ? G.frozenAt : now);
        return true;
      }
      case 'pause': {
        // 止めている間は時計を止める。続けたら、ライブの窓がためている点と同じだけずらす（止めていた時間を途切れに数えない）
        if (d.paused === true) G.frozenAt = numOrNull(d.at);
        else {
          const s = numOrNull(d.shift) || 0;
          for (const p of G.pts) p.t += s;
          G.frozenAt = null;
        }
        return true;
      }
      case 'reset':
        G.pts = []; G.frozenAt = null; G.mode = null;
        return true;
      case 'alive': {
        const m = cleanMode(d.mode);
        if (m || d.mode === null) G.mode = m;
        return true;
      }
      default:
        return false;
    }
  }
  // この窓の時計をライブの窓の時計に合わせる（メッセージに載った向こうの「いま」− こちらの「いま」）。届くまでの数 ms の揺れは
  // ならし、1 秒より大きく変わったら（スリープ・時計の合わせ直し・ライブの窓の開き直し）その値に置き直す
  function syncClock(o) {
    if (typeof o !== 'number' || !Number.isFinite(o)) return;
    if (G.offset === null || Math.abs(o - G.offset) > 1000) G.offset = o;
    else G.offset += (o - G.offset) * 0.2;
  }
  // 灰色にするか（本体の画面がその数字に横線・灰色の箱を出しているとき。LN が来なかった点は灰色にしない）
  function dims(p) {
    const ln = p.ln;
    const att = !!ln && (ln.strike === HSTRIKE_YAW_ALIGN || ln.strike === HSTRIKE_NO_GNSS || ln.strike === HSTRIKE_CALIB);
    return {
      gs: !!ln && (ln.flags & LIVESCR_GST_INVALID) !== 0,
      tas: p.tasClamp || att || (!!ln && (ln.hdr === HDR_TAS_CLAMP || ln.hdr === HDR_TAS_GROUND)),
      ang: att,
    };
  }
  function value(p, key) {
    if (key === 'gamma') return (p.pavg !== null && p.alpha !== null) ? p.pavg - p.alpha : null;
    const v = p[key];
    return (typeof v === 'number' && Number.isFinite(v)) ? v : null;
  }
  // 1 本の線を、つないで描く区間に分ける（値が無い点と GAP_MS より空いた所で切る）。各点に灰色かどうかを付ける
  function segments(pts, key, dimKey) {
    const out = [];
    let cur = null, prevT = 0;
    for (const p of pts) {
      const v = value(p, key);
      if (v === null) { cur = null; continue; }
      if (!cur || p.t - prevT > GAP_MS) { cur = []; out.push(cur); }
      cur.push({ t: p.t, v, dim: dims(p)[dimKey] });
      prevT = p.t;
    }
    return out;
  }
  // 右の数字（いちばん新しい点。STALE_MS より古い・その値が無いときは null）
  function latest(key, dimKey, now) {
    const p = G.pts[G.pts.length - 1];
    if (!p || now - p.t > STALE_MS) return null;
    const v = value(p, key);
    return v === null ? null : { v, dim: dims(p)[dimKey] };
  }

  // ---- 数字（本体のヘッダーと同じ丸め）----
  const f32 = Math.fround;
  const lround = (x) => (x < 0 ? -Math.round(-x) : Math.round(x));
  function fmtGs(v) {          // draw_header() の対地速度（%4.1f。100 以上は %4.0f）。左の空白は付けない
    const m = f32(v);
    const T = global.LiveTFT;
    return (T && T.sprintf) ? T.sprintf(m >= 100.0 ? '%.0f' : '%.1f', m) : m.toFixed(m >= 100 ? 0 : 1);
  }
  function fmtTas(v) {         // drawHeaderTas()（0.1 の位を lround。10 以上は整数で 99 まで）
    const m = f32(v);
    let tenths = lround(f32(m * 10.0));
    if (tenths < 0) tenths = 0;
    if (tenths < 100) return ((tenths / 10) | 0) + '.' + (tenths % 10);
    let whole = lround(m);
    if (whole > 99) whole = 99;
    return String(whole).padStart(2, '0');
  }
  function fmtDeg(v) {         // drawHeaderPitch()（負なら -、ほかは +。0.1 の位を lround。99.9 で頭打ち）
    const neg = v < 0;
    let a = f32(Math.abs(v));
    if (a > f32(99.9)) a = f32(99.9);
    const tenths = lround(f32(a * 10.0));
    const body = tenths < 100 ? ((tenths / 10) | 0) + '.' + (tenths % 10) : String(lround(a)).padStart(2, '0');
    return (neg ? '-' : '+') + body + '°';
  }
  const FMT = { gs: fmtGs, tas: fmtTas, deg: fmtDeg };

  // =====================================================================
  //  窓（ここから下はブラウザだけ）
  // =====================================================================
  const BGS = ['#000000', '#00b140'];    // 黒 / 緑（クロマキー。ライブの窓の「背景」の緑と同じ）
  const UI_KEY = 'pons_live_graph_ui';
  const FONT_UI = 'system-ui, -apple-system, "Segoe UI", "Hiragino Sans", sans-serif';
  const FONT_NUM = 'ui-monospace, Menlo, Consolas, monospace';
  let canvas = null, ctx = null, bg = BGS[1], drawErr = false;   // 既定は緑（OBS のクロマキーでそのまま抜ける。2026-12-07 ユーザー）
  const epochNow = () => performance.timeOrigin + performance.now();
  // 描くときの「いま」（ライブの窓の時計）。一時停止の間は止めた時刻のまま
  const clock = (real) => (G.frozenAt !== null ? G.frozenAt : real + (G.offset || 0));

  function sendHello() {
    for (const w of [G.src, global.opener]) {
      try {
        if (w && w !== global && !w.closed) { w.postMessage({ k: MSG, type: 'hello' }, '*'); return; }
      } catch (e) {}
    }
  }
  function liveClosed() {
    try {
      const s = G.src || global.opener;
      return !s || s.closed;
    } catch (e) { return false; }
  }
  function onMessage(ev) {
    const real = epochNow();
    const d = ev.data;
    if (!d || typeof d !== 'object' || d.k !== MSG) return;
    // つながり直した（hist）ときは、ならさずに置き直す（ライブの窓を開き直すと、1 秒未満のずれでも時計の元が変わる）
    if (d.type === 'hist' && numOrNull(d.now) !== null) G.offset = null;
    syncClock(numOrNull(d.now) !== null ? d.now - real : null);
    if (!handle(d, clock(real))) return;
    G.lastMsgAt = real;
    if (ev.source && ev.source !== global) G.src = ev.source;
  }

  // 文字を黒で縁取ってから塗る（動画の明るい所でも暗い所でも読める）
  function outlined(t, x, y) {
    const m = /(\d+(?:\.\d+)?)px/.exec(ctx.font);
    ctx.save();
    ctx.lineJoin = 'round';
    ctx.lineWidth = Math.max(2.5, (m ? parseFloat(m[1]) : 12) * 0.25);
    ctx.strokeStyle = COL.halo;
    ctx.strokeText(t, x, y);
    ctx.restore();
    ctx.fillText(t, x, y);
  }
  function drawFrame() {
    const real = epochNow(), now = clock(real);
    const dpr = global.devicePixelRatio || 1;
    const W = Math.max(1, global.innerWidth | 0), H = Math.max(1, global.innerHeight | 0);
    const cw = Math.round(W * dpr), ch = Math.round(H * dpr);
    if (canvas.width !== cw || canvas.height !== ch) { canvas.width = cw; canvas.height = ch; }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, W, H);
    trim(now);
    // 文字の大きさ（幅が配信の窓と同じ 1 倍になって狭いので、幅の 1/40 まで大きくする）
    const fs = Math.max(10, Math.min(28, Math.round(Math.min(H / 28, W / 40))));
    const h1 = Math.round(H / 2);
    drawPanel(0, 0, W, h1, AX_MPS, SERIES_TOP, now, fs);
    drawPanel(0, h1, W, H - h1, AX_DEG, SERIES_BOT, now, fs);
    ctx.fillStyle = COL.grid0;
    ctx.fillRect(0, h1, W, 1);
    // 札（右上）: デモ・記録の再生（配信に流しても本物と取り違えないように。ライブの画面の帯の DEMO と同じ考え）と、つながりの状態
    const link = liveClosed() ? 'ライブの窓が閉じています' : (G.lastMsgAt === -Infinity) ? 'ライブの窓を待っています' : '';
    const tag = [MODE_TAG[G.mode] || '', link].filter(Boolean).join('　');
    if (tag) {
      ctx.font = `bold ${Math.round(fs * 0.9)}px ${FONT_UI}`;
      ctx.fillStyle = COL.warn;
      ctx.textAlign = 'right';
      ctx.textBaseline = 'middle';
      outlined(tag, W - fs * 0.6, Math.round(fs * 1.0));
    }
  }
  function drawPanel(x, y, w, h, ax, series, now, fs) {
    const padT = Math.round(fs * 2.0), padB = Math.round(fs * 1.8);
    const lw = Math.round(fs * 2.8);
    const rw = Math.round(Math.min(w * 0.28, fs * 8.5));
    const x0 = x + lw, x1 = x + w - rw - Math.round(fs * 0.6);
    const top = y + padT, bot = y + h - padB;
    if (x1 - x0 < 20 || bot - top < 20) return;
    const span = ax.max - ax.min;
    const py = (v) => bot - (Math.min(ax.max, Math.max(ax.min, v)) - ax.min) / span * (bot - top);
    const px = (t) => x1 - (now - t) / WINDOW_MS * (x1 - x0);
    ctx.save();
    ctx.lineWidth = 1;
    // 横の目盛り（目盛りの数字は太字で大きめ。2026-12-03、ユーザー。縦の目盛りと時間の両方）
    ctx.font = `bold ${Math.round(fs * 1.05)}px ${FONT_UI}`;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    const nStep = Math.round(span / ax.step);
    for (let i = 0; i <= nStep; i++) {
      const v = ax.min + i * ax.step;
      const yy = Math.round(py(v)) + 0.5;
      ctx.strokeStyle = (ax.zero && v === 0) ? COL.grid0 : COL.grid;
      ctx.beginPath(); ctx.moveTo(x0, yy); ctx.lineTo(x1, yy); ctx.stroke();
      if (v % ax.label === 0) { ctx.fillStyle = COL.axis; outlined(String(v), x0 - fs * 0.35, yy); }
    }
    // 縦の目盛り（5 秒ごと。いまが右の端）
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let s = 0; s * 1000 <= WINDOW_MS; s += 5) {
      const xx = Math.round(x1 - s * 1000 / WINDOW_MS * (x1 - x0)) + 0.5;
      ctx.strokeStyle = COL.grid;
      ctx.beginPath(); ctx.moveTo(xx, top); ctx.lineTo(xx, bot); ctx.stroke();
      if (s % 10 === 0) {
        // 両端は内側へ揃える（左の端の -30s が縦の目盛りの数字と、右の端の 0s が右の数字と重ならないように）
        const last = s * 1000 >= WINDOW_MS;
        ctx.textAlign = last ? 'left' : (s === 0 ? 'right' : 'center');
        ctx.fillStyle = COL.axis;
        outlined(s === 0 ? '0s' : `-${s}s`, last ? x0 + 2 : (s === 0 ? x1 - 2 : xx), bot + fs * 0.25);
      }
    }
    // 単位と凡例（左上）
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    const ly = y + padT * 0.5;
    let lx = x + fs * 0.5;
    ctx.font = `${Math.round(fs * 0.8)}px ${FONT_UI}`;
    ctx.fillStyle = COL.axis;
    outlined(ax.unit, lx, ly);
    lx += ctx.measureText(ax.unit).width + fs * 1.2;
    ctx.font = `bold ${Math.round(fs * 0.9)}px ${FONT_UI}`;
    for (const s of series) {
      for (const pass of [0, 1]) {
        ctx.strokeStyle = pass ? s.color : COL.halo;
        ctx.lineWidth = Math.max(2, fs * 0.16) + (pass ? 0 : 3);
        ctx.beginPath(); ctx.moveTo(lx, ly); ctx.lineTo(lx + fs * 1.4, ly); ctx.stroke();
      }
      lx += fs * 1.8;
      ctx.fillStyle = s.color;
      outlined(s.label, lx, ly);
      lx += ctx.measureText(s.label).width + fs * 1.2;
    }
    // 線（枠の中だけ。左の端から出ていく線は切る）
    ctx.save();
    ctx.beginPath();
    ctx.rect(x0, top - 2, x1 - x0, bot - top + 4);
    ctx.clip();
    const LW = Math.max(2, fs * 0.16), R = LW * 1.3;
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    for (const s of series) {
      for (const seg of segments(G.pts, s.key, s.dim)) {
        // 先に黒で太めに引いてから色で引く（クロマキーで動画に重ねたときの縁取り）
        for (const pass of [0, 1]) {
          ctx.lineWidth = pass ? LW : LW + 3;
          for (let i = 1; i < seg.length; i++) {
            const a = seg[i - 1], b = seg[i];
            ctx.strokeStyle = pass ? (b.dim ? COL.dim : s.color) : COL.halo;
            ctx.beginPath(); ctx.moveTo(px(a.t), py(a.v)); ctx.lineTo(px(b.t), py(b.v)); ctx.stroke();
          }
        }
        // 点（1 つだけの点も見えるように）。目盛りの外は端に三角（数字は右に本当の値）
        for (const q of seg) {
          const xx = px(q.t);
          if (xx < x0 - 3 * R || xx > x1 + 3 * R) continue;
          ctx.fillStyle = q.dim ? COL.dim : s.color;
          ctx.beginPath();
          if (q.v > ax.max) { ctx.moveTo(xx, top - 1); ctx.lineTo(xx - R * 1.6, top + R * 2.6); ctx.lineTo(xx + R * 1.6, top + R * 2.6); }
          else if (q.v < ax.min) { ctx.moveTo(xx, bot + 1); ctx.lineTo(xx - R * 1.6, bot - R * 2.6); ctx.lineTo(xx + R * 1.6, bot - R * 2.6); }
          else ctx.arc(xx, py(q.v), R, 0, Math.PI * 2);
          ctx.fill();
          ctx.lineWidth = 1.5; ctx.strokeStyle = COL.halo; ctx.stroke();
        }
      }
    }
    ctx.restore();
    // 右の数字（いちばん新しい点）
    const rx0 = x1 + Math.round(fs * 0.6), rx1 = x + w - Math.round(fs * 0.4);
    const rowH = (bot - top) / series.length;
    for (let i = 0; i < series.length; i++) {
      const s = series[i];
      const ry = top + rowH * i;
      const Lt = latest(s.key, s.dim, now);
      const txt = Lt ? FMT[s.fmt](Lt.v) : '--';
      ctx.font = `bold ${Math.round(fs * 0.8)}px ${FONT_UI}`;
      ctx.fillStyle = s.color;
      ctx.textAlign = 'left';
      ctx.textBaseline = 'top';
      outlined(s.label, rx0, ry + fs * 0.1);
      let big = Math.max(8, Math.min(rowH * 0.62, fs * 2.6));
      ctx.font = `bold ${Math.round(big)}px ${FONT_NUM}`;
      const tw = ctx.measureText(txt).width;
      if (tw > rx1 - rx0 && tw > 0) {
        big = Math.max(8, big * (rx1 - rx0) / tw);
        ctx.font = `bold ${Math.round(big)}px ${FONT_NUM}`;
      }
      ctx.fillStyle = (!Lt || Lt.dim) ? COL.dim : s.color;
      ctx.textAlign = 'right';
      ctx.textBaseline = 'bottom';
      outlined(txt, rx1, ry + rowH - fs * 0.05);
    }
    ctx.restore();
  }
  let lastDrawAt = -Infinity;
  function frameLoop(ts) {
    requestAnimationFrame(frameLoop);
    if (ts - lastDrawAt < FRAME_MS) return;
    lastDrawAt = ts;
    // ★ 1 コマの失敗（思わぬ値）で描く輪が例外を出し続けないように、ここで止める
    try { drawFrame(); }
    catch (e) { if (!drawErr) { drawErr = true; console.error(e); } }
  }

  function setBg(v) {
    if (!BGS.includes(v)) return;
    bg = v;
    document.body.style.background = v;
    const sel = document.getElementById('sel-gbg');
    if (sel) sel.value = v;
    try { localStorage.setItem(UI_KEY, JSON.stringify({ bg })); } catch (e) {}
  }
  function init() {
    canvas = document.getElementById('graph');
    if (!canvas) return;
    ctx = canvas.getContext('2d');
    try {
      const s = JSON.parse(localStorage.getItem(UI_KEY) || '{}');
      if (s && BGS.includes(s.bg)) bg = s.bg;
    } catch (e) {}
    document.body.style.background = bg;
    const sel = document.getElementById('sel-gbg');
    if (sel) {
      sel.value = bg;
      sel.onchange = () => { setBg(sel.value); sel.blur(); };
    }
    // 背景の切り替え: B キー、またはマウスを動かすと右上に出る選択（3 秒で消える。配信に映り込まないように）
    document.addEventListener('keydown', (e) => {
      if (e.target && e.target.tagName === 'SELECT') return;
      if (e.key === 'b' || e.key === 'B') setBg(bg === BGS[0] ? BGS[1] : BGS[0]);
    });
    let hideT = 0;
    const hide = () => {
      if (sel && document.activeElement === sel) { hideT = setTimeout(hide, 3000); return; }
      document.body.classList.remove('show-ctl');
    };
    document.addEventListener('mousemove', () => {
      document.body.classList.add('show-ctl');
      clearTimeout(hideT);
      hideT = setTimeout(hide, 3000);
    });
    global.addEventListener('message', onMessage);
    sendHello();
    setInterval(() => { if (epochNow() - G.lastMsgAt > ALIVE_MS) sendHello(); }, HELLO_MS);
    requestAnimationFrame(frameLoop);
  }

  global.LiveGraph = { handle, segments, dims, value, latest, syncClock, fmtGs, fmtTas, fmtDeg, G, MSG, WINDOW_MS, KEEP_MS, GAP_MS, STALE_MS };
  if (typeof document !== 'undefined' && document.getElementById) {
    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
    else init();
  }
})(typeof window !== 'undefined' ? window : globalThis);
