// ============================================================
// File    : tools/repons/analysis_lateral.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : 飛行解析の「横モード（ダッチロール・速さごと）」の計算（DOM を触らない）。
//           直進の区間を 30 秒の窓に切り、窓ごとにヨーレートの自己相関へ減衰振動を当てはめて周期を出し、速さで並べる。
//           尾翼の風見は動圧（速さ²）に比例し、上反角の翼が横滑りで出す逆向きのヨーは速さによらないので ω_n² ≈ a·V² − c。
//           直線を伸ばして ω_n = 0 になる速さ √(c/a) を「風見が 0 になる速さ」として、ブートストラップの 90% の幅が狭いときだけ出す。
//           設計は docs/pons_repons_analysis_plan.md §4.3。画面は analysis_ui.js の renderLateralTab。
//           試験は test/analysis_lateral_test.js（check_release.py から回る）。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-21
// ============================================================

(function (global) {
  'use strict';

  const DSP = global.PonsAnalysisDSP;

  const DEF = {
    fs: 2.0,                // 並べ直す間隔 [Hz]（飛行 CSV は 2 Hz）
    winSec: 30,             // 窓の長さ [s]（重ねない。ブートストラップで窓を独立に扱うため）
    turnThreshDegS: 1.5,    // 10 秒平均の |r| がこれを超えたら旋回とみなし、前後 guardSec も外す
    turnAvgSec: 10,
    guardSec: 5,
    minGs: 3.0,             // 対地 [m/s] これ未満は使わない（地上・発進）
    maxGapSec: 3.0,         // 記録がこれより空いたら区間を切る
    // 帯域通過（周期 40 秒〜約 1.7 秒）。上を低くすると短い周期ほど弱まって周期が長めに出て、0.8 Hz まで開けると 2〜4 秒の揺れが混ざる
    bandLowHz: 1 / 40,
    bandHighHz: 0.6,
    maxLagSec: 15,          // 自己相関を見る長さ [s]
    tMinSec: 2, tMaxSec: 18,  // 当てはめる周期の範囲 [s]
    minR2: 0.5,             // 自己相関の当てはまりの下限
    maxZeta: 0.6,           // 減衰比がこれを超えると自己相関がほとんど振れず、周期が決まらない
    speedBin: 0.5,          // 速さの区切り [m/s]
    minBinWins: 5,          // 区切りに要る窓の数
    minBins: 3,             // 風見が 0 になる速さに要る区切りの数
    maxSpeedChange: 0.5,    // 窓の前半と後半の速さの平均の差 [m/s] がこれを超えた窓は速さで並べない（最大 − 最小だと記録のゆらぎで落ちすぎる）
    minSpeedFrac: 0.8,      // 窓の中で速さが記録されている割合の下限
    bootN: 1000,
    bootSeed: 20261220,     // 毎回同じ答えにする（開くたびに数字が揺れないように）
    vwcMaxCiWidth: 1.0,     // 90% の幅がこれ以下のときだけ出す [m/s]
    minAPos: 0.95           // 傾き a > 0（速いほど周期が短い）になるブートストラップの割合
  };

  function median(a) { return quantile(a, 0.5); }
  function quantile(a, q) {
    const s = a.filter(Number.isFinite).sort((x, y) => x - y);
    if (s.length === 0) return NaN;
    const pos = (s.length - 1) * q;
    const i = Math.floor(pos), f = pos - i;
    return i + 1 < s.length ? s[i] + f * (s[i + 1] - s[i]) : s[i];
  }

  // 再現できる疑似乱数（mulberry32）
  function rng(seed) {
    let a = seed >>> 0;
    return function () {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // 等間隔に並べ直す。記録が maxGap より空いた所は NaN（空いた所をまたいで補間しない）。
  // getter が角度なら unwrap してから補間する。
  function gridChannel(records, getter, tg, maxGap, isAngle) {
    const ts = [], ys = [];
    for (const r of records) {
      const v = getter(r);
      if (v !== null && v !== undefined && Number.isFinite(v)) { ts.push(r.t); ys.push(v); }
    }
    const out = new Float64Array(tg.length).fill(NaN);
    if (ts.length < 2) return out;
    let src = ys;
    if (isAngle) {
      src = new Array(ys.length);
      src[0] = ys[0];
      let off = 0;
      for (let i = 1; i < ys.length; i++) {
        let d = ys[i] - ys[i - 1];
        while (d > 180) { off -= 360; d -= 360; }
        while (d < -180) { off += 360; d += 360; }
        src[i] = ys[i] + off;
      }
    }
    let j = 0;
    for (let k = 0; k < tg.length; k++) {
      const t = tg[k];
      while (j < ts.length - 2 && ts[j + 1] < t) j++;
      const tA = ts[j], tB = ts[j + 1];
      if (t < tA - 1e-6 || t > tB + 1e-6 || tB - tA > maxGap) continue;
      const f = tB > tA ? (t - tA) / (tB - tA) : 0;
      out[k] = src[j] + f * (src[j + 1] - src[j]);
    }
    return out;
  }

  // mask が真の連続した区間 [a, b) の一覧
  function runsOf(mask, minLen) {
    const out = [];
    let a = -1;
    for (let i = 0; i <= mask.length; i++) {
      const on = i < mask.length && mask[i];
      if (on && a < 0) a = i;
      if (!on && a >= 0) { if (i - a >= minLen) out.push([a, i]); a = -1; }
    }
    return out;
  }

  // 2 つの信号の正規化した相互相関の最大（|ずれ| ≤ maxLag 個）。ロールとヨーレートが一緒に揺れているかの目安。
  function maxXcorr(x, y, maxLag) {
    const n = x.length;
    let mx = 0, my = 0;
    for (let i = 0; i < n; i++) { mx += x[i]; my += y[i]; }
    mx /= n; my /= n;
    let sx = 0, sy = 0;
    for (let i = 0; i < n; i++) { sx += (x[i] - mx) ** 2; sy += (y[i] - my) ** 2; }
    if (sx <= 1e-12 || sy <= 1e-12) return NaN;
    let best = 0;
    for (let lag = -maxLag; lag <= maxLag; lag++) {
      let s = 0;
      for (let i = 0; i < n; i++) {
        const j = i + lag;
        if (j < 0 || j >= n) continue;
        s += (x[i] - mx) * (y[j] - my);
      }
      const c = Math.abs(s) / Math.sqrt(sx * sy);
      if (c > best) best = c;
    }
    return best;
  }

  // ω_n² = a·V² − c の最小二乗（点は窓ごと）
  function fitLine(V, W) {
    let n = V.length, sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (let i = 0; i < n; i++) {
      const x = V[i] * V[i], y = W[i] * W[i];
      sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    const den = n * sxx - sx * sx;
    if (n < 3 || Math.abs(den) < 1e-12) return null;
    const a = (n * sxy - sx * sy) / den;
    const b = (sy - a * sx) / n;          // ω_n² = a·V² + b（c = −b）
    const c = -b;
    const vwc = a > 0 ? (c > 0 ? Math.sqrt(c / a) : 0) : NaN;
    return { a, c, vwc };
  }

  // 周期 ∝ 速さ^p の p（対数の直線の傾き）
  function fitPower(V, T) {
    let n = V.length, sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (let i = 0; i < n; i++) {
      const x = Math.log(V[i]), y = Math.log(T[i]);
      sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    const den = n * sxx - sx * sx;
    return (n < 3 || Math.abs(den) < 1e-12) ? NaN : (n * sxy - sx * sy) / den;
  }

  // records: { t, gs, tt, yaw, yawIsTrack, roll, csvIas, iasUnavailable }（player.js と比較用 CSV の形）
  // opts: DEF を上書きする値。signal: 'yaw' | 'track' で信号を決め打ちにできる（無ければ自動）
  function analyze(records, tStart, tEnd, opts) {
    const P = Object.assign({}, DEF, opts || {});
    const fs = P.fs;
    const recs = records.filter(r => r.t >= tStart - P.maxGapSec && r.t <= tEnd + P.maxGapSec);
    const out = { params: P, windows: [], bins: [], reason: '' };
    if (recs.length < 10) { out.reason = '記録が少ない'; return out; }

    // 記録の間隔。1 秒ごとの古いログ（2025 年など）は短い周期が見えないので、帯域と探す周期の下を上げる
    const dts = [];
    for (let i = 1; i < recs.length; i++) { const d = recs[i].t - recs[i - 1].t; if (d > 0) dts.push(d); }
    out.dtMed = quantile(dts, 0.5);
    out.coarse = out.dtMed > 0.75;
    if (out.coarse) {
      const nyq = 0.5 / out.dtMed;
      P.bandHighHz = Math.min(P.bandHighHz, 0.8 * nyq);
      P.tMinSec = Math.max(P.tMinSec, Math.ceil(1 / P.bandHighHz));
    }

    // 信号: 機首方位（CSV の yaw）があればその変化、無ければ航跡の変化（風に流される分が混ざる）
    let nFly = 0, nYaw = 0;
    for (const r of recs) {
      if (!(Number.isFinite(r.gs) && r.gs >= P.minGs)) continue;
      nFly++;
      if (!r.yawIsTrack && Number.isFinite(r.yaw)) nYaw++;
    }
    out.signal = (P.signal === 'yaw' || P.signal === 'track') ? P.signal : ((nFly > 0 && nYaw >= 0.8 * nFly) ? 'yaw' : 'track');

    const t0 = Math.max(tStart, recs[0].t), t1 = Math.min(tEnd, recs[recs.length - 1].t);
    const n = Math.floor((t1 - t0) * fs) + 1;
    if (!(n > P.winSec * fs)) { out.reason = `${P.winSec} 秒より短い`; return out; }
    const tg = new Float64Array(n);
    for (let k = 0; k < n; k++) tg[k] = t0 + k / fs;
    const head = gridChannel(recs, out.signal === 'yaw' ? (r => r.yawIsTrack ? null : r.yaw) : (r => r.tt), tg, P.maxGapSec, true);
    const roll = gridChannel(recs, r => r.roll, tg, P.maxGapSec, false);
    const spd = gridChannel(recs, r => (r.iasUnavailable ? null : r.csvIas), tg, P.maxGapSec, false);
    const gs = gridChannel(recs, r => r.gs, tg, P.maxGapSec, false);

    // ヨーレート r [°/s]（動いている間の連続した区間ごとに 5 点の差分。3 点だと 2 Hz では短い周期ほど弱まる）
    const valid = new Uint8Array(n);
    for (let k = 0; k < n; k++) valid[k] = (Number.isFinite(head[k]) && Number.isFinite(gs[k]) && gs[k] >= P.minGs) ? 1 : 0;
    const r = new Float64Array(n).fill(NaN);
    const rSlow = new Float64Array(n).fill(NaN);
    const excl = new Uint8Array(n).fill(1);     // 1 = 使わない（旋回・地上・欠け）
    for (const [a, b] of runsOf(valid, 8)) {
      const hs = head.subarray(a, b);
      const m = b - a;
      for (let i = 0; i < m; i++) {
        let d;
        if (i >= 2 && i <= m - 3) d = (-hs[i + 2] + 8 * hs[i + 1] - 8 * hs[i - 1] + hs[i - 2]) * fs / 12;
        else if (i >= 1 && i <= m - 2) d = (hs[i + 1] - hs[i - 1]) * 0.5 * fs;
        else d = (i === 0) ? (hs[1] - hs[0]) * fs : (hs[m - 1] - hs[m - 2]) * fs;
        r[a + i] = d;
      }
      const sl = DSP.movingAverage(r.subarray(a, b), Math.round(P.turnAvgSec * fs));
      for (let i = 0; i < m; i++) { rSlow[a + i] = sl[i]; excl[a + i] = 0; }
    }
    const guard = Math.round(P.guardSec * fs);
    for (let k = 0; k < n; k++) {
      if (Number.isFinite(rSlow[k]) && Math.abs(rSlow[k]) > P.turnThreshDegS) {
        for (let j = Math.max(0, k - guard); j <= Math.min(n - 1, k + guard); j++) excl[j] = 1;
      }
    }
    out.t = tg; out.r = r; out.excl = excl;

    // 直進の区間を窓に切る（区間の余りは前後に半分ずつ捨てる）
    const nw = Math.round(P.winSec * fs);
    const maxLag = Math.min(Math.round(P.maxLagSec * fs), Math.floor(nw / 2));
    const clean = new Uint8Array(n);
    for (let k = 0; k < n; k++) clean[k] = excl[k] ? 0 : 1;
    const cleanRuns = runsOf(clean, nw);
    out.cleanSec = cleanRuns.reduce((s, [a, b]) => s + (b - a), 0) / fs;
    out.flySec = valid.reduce((s, v) => s + v, 0) / fs;
    for (const [a, b] of cleanRuns) {
      const rb = DSP.bandpassZeroPhase(DSP.detrendLinear(r.subarray(a, b)), fs, P.bandLowHz, P.bandHighHz);
      let rollOk = true;
      for (let k = a; k < b; k++) if (!Number.isFinite(roll[k])) { rollOk = false; break; }
      const lb = rollOk ? DSP.bandpassZeroPhase(DSP.detrendLinear(roll.subarray(a, b)), fs, P.bandLowHz, P.bandHighHz) : null;
      const m = Math.floor((b - a) / nw);
      const off = Math.floor(((b - a) - m * nw) / 2);
      for (let j = 0; j < m; j++) {
        const i0 = off + j * nw;           // 区間の中の位置
        const k0 = a + i0;                  // 全体の位置
        const seg = rb.subarray(i0, i0 + nw);
        const acf = DSP.computeACF(seg, maxLag);
        const fit = DSP.fitDampedOscACF(acf, fs, P.tMinSec, P.tMaxSec);
        const w = { t0: tg[k0], t1: tg[k0 + nw - 1], k0, ok: false, reason: '', acf, T: NaN, zeta: NaN, r2: NaN };
        let s2 = 0;
        for (let i = 0; i < nw; i++) s2 += seg[i] * seg[i];
        w.rStd = Math.sqrt(s2 / nw);
        if (fit) {
          // 当てはめの T は 2π/ω_n。画面に出す周期は見たままの揺れの周期 2π/ω_d
          w.wn = 2 * Math.PI / fit.T;
          w.T = fit.T / Math.sqrt(1 - fit.zeta * fit.zeta);
          w.zeta = fit.zeta; w.r2 = fit.r2; w.fitCurve = fit.fitCurve;
        }
        if (!fit) w.reason = '当てはめられない';
        else if (fit.r2 < P.minR2) w.reason = `当てはまりが悪い（R² ${fit.r2.toFixed(2)}）`;
        else if (fit.T <= P.tMinSec + 0.25 || fit.T >= P.tMaxSec - 0.5) w.reason = '周期が探す範囲の端';
        else if (fit.zeta > P.maxZeta) w.reason = `減衰が強く周期が決まらない（ζ ${fit.zeta.toFixed(2)}）`;
        else w.ok = true;
        // ロール（あれば）: 自己相関（図に重ねる）と、ヨーレートとの連動
        if (lb) {
          const ls = lb.subarray(i0, i0 + nw);
          w.acfRoll = DSP.computeACF(ls, maxLag);
          w.link = maxXcorr(seg, ls, Number.isFinite(w.T) ? Math.max(1, Math.round(w.T * fs / 2)) : Math.round(2 * fs));
        }
        // 速さ（窓の平均。記録の少ない窓・前半と後半で速さが変わった窓は速さで並べない）
        let cnt = 0, sum = 0, c1 = 0, s1 = 0, c2 = 0, s2v = 0;
        for (let i = 0; i < nw; i++) {
          const v = spd[k0 + i];
          if (!Number.isFinite(v)) continue;
          cnt++; sum += v;
          if (i < nw / 2) { c1++; s1 += v; } else { c2++; s2v += v; }
        }
        w.speed = cnt >= P.minSpeedFrac * nw ? sum / cnt : NaN;
        w.speedChange = (c1 > 0 && c2 > 0) ? Math.abs(s2v / c2 - s1 / c1) : NaN;
        w.speedOk = Number.isFinite(w.speed) && w.speedChange <= P.maxSpeedChange;
        out.windows.push(w);
      }
    }

    const acc = out.windows.filter(w => w.ok);
    out.nAccepted = acc.length;
    if (out.windows.length === 0) {
      out.reason = `${P.winSec} 秒以上続く直進が無い（直進は合わせて ${out.cleanSec.toFixed(0)} 秒）`;
      return out;
    }
    if (acc.length === 0) { out.reason = '周期の当てはまる窓が無い'; return out; }
    out.Tmed = median(acc.map(w => w.T));
    out.Tq1 = quantile(acc.map(w => w.T), 0.25);
    out.Tq3 = quantile(acc.map(w => w.T), 0.75);
    out.zetaMed = median(acc.map(w => w.zeta));
    out.linkMed = median(acc.map(w => w.link));
    out.rStdMed = median(acc.map(w => w.rStd));

    // 速さで並べる
    const ws = acc.filter(w => w.speedOk);
    out.nSpeed = ws.length;
    if (ws.length === 0) {
      out.speedReason = acc.some(w => Number.isFinite(w.speed)) ? '窓の中で速さが変わりすぎる' : '速さの記録が無い';
      return out;
    }
    const sp = ws.map(w => w.speed);
    out.speedLo = quantile(sp, ws.length >= 20 ? 0.05 : 0);
    out.speedHi = quantile(sp, ws.length >= 20 ? 0.95 : 1);
    const byBin = new Map();
    for (const w of ws) {
      const key = Math.floor(w.speed / P.speedBin + 1e-9);
      if (!byBin.has(key)) byBin.set(key, []);
      byBin.get(key).push(w);
    }
    for (const key of [...byBin.keys()].sort((x, y) => x - y)) {
      const g = byBin.get(key);
      if (g.length < P.minBinWins) continue;
      out.bins.push({
        lo: key * P.speedBin, hi: (key + 1) * P.speedBin, n: g.length,
        vMean: g.reduce((s, w) => s + w.speed, 0) / g.length,
        Tmed: median(g.map(w => w.T)), Tq1: quantile(g.map(w => w.T), 0.25), Tq3: quantile(g.map(w => w.T), 0.75)
      });
    }

    // ω_n² = a·V² − c と、ブートストラップの 90% の幅
    const V = ws.map(w => w.speed), W = ws.map(w => w.wn), T = ws.map(w => w.T);
    const f0 = fitLine(V, W);
    if (f0) {
      out.fit = f0;
      out.power = fitPower(V, T);
      const rand = rng(P.bootSeed);
      const vwcs = [], pows = [];
      let aPos = 0;
      for (let b = 0; b < P.bootN; b++) {
        const Vb = [], Wb = [], Tb = [];
        for (let i = 0; i < V.length; i++) {
          const j = Math.floor(rand() * V.length);
          Vb.push(V[j]); Wb.push(W[j]); Tb.push(T[j]);
        }
        const fb = fitLine(Vb, Wb);
        if (fb && fb.a > 0) { aPos++; vwcs.push(fb.vwc); }
        pows.push(fitPower(Vb, Tb));
      }
      out.aPosFrac = aPos / P.bootN;
      out.vwcLo = quantile(vwcs, 0.05);
      out.vwcHi = quantile(vwcs, 0.95);
      out.powerLo = quantile(pows, 0.05);
      out.powerHi = quantile(pows, 0.95);
      // 速さとの関係は、見たまま比べられる周期の側（周期 ∝ 速さ^p の p の 90% の幅）で言う
      out.trend = out.bins.length < 2 ? null : (out.powerHi < 0 ? 'shorter' : (out.powerLo > 0 ? 'longer' : 'unclear'));
    }
    const rangeTxt = `${P.speedBin} m/s の区切りに ${P.minBinWins} 窓以上あるのは ${out.bins.length} 個`;
    if (out.bins.length < P.minBins) {
      out.vwcReason = `速さの幅が狭い（${rangeTxt}。${P.minBins} 個要る）`;
    } else if (!f0 || !(out.aPosFrac >= P.minAPos)) {
      out.vwcReason = '速いほど周期が短くなる、とはっきり言えない';
    } else if (!(out.vwcHi - out.vwcLo <= P.vwcMaxCiWidth) || !(out.vwcLo > 0)) {
      out.vwcReason = `90% の幅が ${out.vwcLo.toFixed(1)}〜${out.vwcHi.toFixed(1)} m/s と広い（速さ ${out.speedLo.toFixed(1)}〜${out.speedHi.toFixed(1)} m/s からは伸ばしきれない）`;
    } else {
      out.vwc = f0.vwc;
    }
    return out;
  }

  // 当てはめた ω_n² = a·V² − c から、その速さの見たままの周期 2π/ω_d（ζ は全体の中央値）。図の線を描く用
  function periodAt(fit, V, zeta) {
    const wn2 = fit.a * V * V - fit.c;
    if (!(wn2 > 0)) return NaN;
    const z = Number.isFinite(zeta) ? Math.min(0.9, Math.max(0, zeta)) : 0;
    return 2 * Math.PI / (Math.sqrt(wn2) * Math.sqrt(1 - z * z));
  }

  global.PonsLateral = { DEF, analyze, periodAt };
})(typeof window !== 'undefined' ? window : this);
