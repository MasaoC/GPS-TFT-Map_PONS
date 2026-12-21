// ============================================================
// File    : tools/repons/test/analysis_lateral_test.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : analysis_lateral.js（ダッチロールを速さごとに）の試験。run_analysis_tests.py が jsc で analysis_dsp.js・analysis_lateral.js のあとに読む。
//           ω_n² = a·V² − c に従う減衰振動を乱れで揺らした合成の飛行で、周期・速さの区切り・「風見が 0 になる速さ」が戻るか、
//           速さの幅が狭いと出さないか、旋回・記録の空き・方位の無いログ・速さの無いログ・減衰の強い揺れの扱いを確かめる。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-21
// ============================================================
var LAT = PonsLateral;
var nFail = 0;
function check(ok, what) {
  print((ok ? 'OK   ' : 'NG   ') + what);
  if (!ok) nFail++;
}

// ---- 合成の飛行 ----
function mulberry(seed) {
  var a = seed >>> 0;
  return function () {
    a = (a + 0x6D2B79F5) >>> 0;
    var t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
// 正しい答え: 風見が 0 になる速さ 5.0 m/s（ω_n² = A·V² − C）
var A = 0.049, C = 0.049 * 25.0, ZETA = 0.2;
function truePeriod(V) { var wn = Math.sqrt(A * V * V - C); return 2 * Math.PI / (wn * Math.sqrt(1 - ZETA * ZETA)); }

// blocks: [{ V: 速さ, dur: 秒, turn: 旋回の角速度（°/s。省略で 0） }]
// opt: { seed, noYaw, noSpeed, gap: [t0, t1]（この間の記録を消す）, zeta（減衰比。省略で ZETA） }
function makeFlight(blocks, opt) {
  opt = opt || {};
  var rand = mulberry(opt.seed || 7);
  var zeta = opt.zeta || ZETA;
  var gauss = function () { var u = Math.max(1e-12, rand()), v = rand(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };
  var dt = 0.02, x = 0, xv = 0, yaw = 90, t = 0, recs = [], hist = [];
  var nextOut = 0;
  for (var b = 0; b < blocks.length; b++) {
    var blk = blocks[b];
    var wn = Math.sqrt(A * blk.V * blk.V - C);
    var sigma = 0.5 * Math.sqrt(4 * zeta * wn * wn * wn);   // 揺れの大きさ（ヨーレートの標準偏差）を 0.5 °/s にそろえる
    var steps = Math.round(blk.dur / dt);
    for (var s = 0; s < steps; s++) {
      xv += (-2 * zeta * wn * xv - wn * wn * x) * dt + sigma * Math.sqrt(dt) * gauss();
      x += xv * dt;
      var rr = x + (blk.turn || 0);
      yaw += rr * dt;
      t += dt;
      hist.push(x);
      if (t >= nextOut - 1e-9) {
        nextOut += 0.5;
        if (opt.gap && t > opt.gap[0] && t < opt.gap[1]) continue;
        var lagIdx = Math.max(0, hist.length - 1 - Math.round(0.6 / dt));
        var yw = ((yaw % 360) + 360) % 360;
        recs.push({
          t: Math.round(t * 100) / 100,
          gs: blk.V,
          tt: Math.round(yw * 10) / 10,
          yaw: opt.noYaw ? yw : Math.round(yw * 100) / 100,
          yawIsTrack: !!opt.noYaw,
          roll: Math.round((3.0 * hist[lagIdx] + 0.3 * gauss()) * 100) / 100,
          csvIas: opt.noSpeed ? null : Math.round((blk.V + 0.05 * gauss()) * 10) / 10,
          iasUnavailable: !!opt.noSpeed
        });
      }
    }
  }
  return recs;
}
function lastT(recs) { return recs[recs.length - 1].t; }

// ---- 1) 速さの幅が広い飛行: 周期と風見が 0 になる速さが戻る ----
// 速さは区切り（0.5 m/s）の真ん中に置く（ちょうど境目だと 1 つの速さが 2 つの区切りに分かれる）
var wide = makeFlight([{ V: 5.75, dur: 600 }, { V: 6.25, dur: 600 }, { V: 6.75, dur: 600 }, { V: 7.25, dur: 600 }, { V: 7.75, dur: 600 }, { V: 8.25, dur: 600 }], { seed: 11 });
var r1 = LAT.analyze(wide, 0, lastT(wide));
check(r1.signal === 'yaw', '方位（yaw）があればその変化を使う');
check(r1.bins.length === 6, '速さの区切りが 6 つ（' + r1.bins.length + '）');
var worst = 0;
r1.bins.forEach(function (bn) {
  var err = Math.abs(bn.Tmed / truePeriod(bn.vMean) - 1);
  if (err > worst) worst = err;
  print('     速さ ' + bn.vMean.toFixed(1) + ' m/s: 周期 ' + bn.Tmed.toFixed(2) + ' 秒（正しくは ' + truePeriod(bn.vMean).toFixed(2) + '）n=' + bn.n);
});
check(worst <= 0.08, '区切りごとの周期の中央値が正しい値の ±8% 以内（いちばん外れて ' + (worst * 100).toFixed(1) + '%）');
check(Number.isFinite(r1.vwc), '風見が 0 になる速さを出す（' + (Number.isFinite(r1.vwc) ? r1.vwc.toFixed(2) : r1.vwcReason) + '）');
check(Number.isFinite(r1.vwc) && Math.abs(r1.vwc - 5.0) <= 0.5, '  正しい 5.0 m/s に近い（±0.5。90%: ' + (r1.vwcLo || NaN).toFixed(2) + '〜' + (r1.vwcHi || NaN).toFixed(2) + '）');
check(r1.power < -1, '周期 ∝ 速さ^p の p が −1 より急（風見が 0 になる速さがあるとき。p=' + r1.power.toFixed(2) + '）');
check(r1.trend === 'shorter', '「速いほど周期が短い」と言う（p の 90%: ' + r1.powerLo.toFixed(2) + '〜' + r1.powerHi.toFixed(2) + '）');
check(r1.linkMed > 0.5, 'ロールとの連動が高い（' + r1.linkMed.toFixed(2) + '）');

// ---- 2) 速さの幅が狭い飛行（大会の 1 本のような 6.5〜7.3 m/s）: 出さない ----
// 区切りは 3 つそろうが、窓の数は大会ログ並み（8・24・18）で、5.0 m/s まで伸ばすには幅が足りない
// （合成は操縦の乱れが無いので、同じ幅でも 15 分ずつあれば答えを出す。それは正しい動き）
var narrow = makeFlight([{ V: 6.4, dur: 240 }, { V: 6.75, dur: 720 }, { V: 7.25, dur: 540 }], { seed: 23 });
var r2 = LAT.analyze(narrow, 0, lastT(narrow));
print('     狭い飛行: 区切り ' + r2.bins.length + '・90%: ' + (r2.vwcLo || NaN).toFixed(2) + '〜' + (r2.vwcHi || NaN).toFixed(2) + '・答え ' + (r2.vwc || NaN));
check(r2.trend !== 'longer', '狭い飛行でも「速いほど長い」とは言わない（' + r2.trend + '）');
check(r2.bins.length === 3 && Number.isFinite(r2.Tmed) && !Number.isFinite(r2.vwc) && /90% の幅/.test(r2.vwcReason || ''),
      '速さの幅が狭いと周期だけ出して、風見が 0 になる速さは出さない（' + r2.vwcReason + '）');

// ---- 3) 旋回は外す（前後 5 秒も）----
var turned = makeFlight([{ V: 7.0, dur: 300 }, { V: 7.0, dur: 60, turn: 6 }, { V: 7.0, dur: 300 }], { seed: 5 });
var r3 = LAT.analyze(turned, 0, lastT(turned));
var overlap = r3.windows.some(function (w) { return w.t1 > 300 - 5 && w.t0 < 360 + 5; });
check(r3.windows.length >= 15 && !overlap, '旋回（300〜360 秒）と前後 5 秒にかかる窓を作らない（窓 ' + r3.windows.length + '）');

// ---- 4) 方位の無いログは航跡の変化で ----
var noYaw = makeFlight([{ V: 7.0, dur: 600 }], { seed: 9, noYaw: true });
var r4 = LAT.analyze(noYaw, 0, lastT(noYaw));
check(r4.signal === 'track' && r4.nAccepted >= 10, '方位が無いと航跡の変化を使う（窓 ' + r4.nAccepted + '）');

// ---- 5) 速さの記録が無いログ: 周期は出し、速さでは並べない ----
var noSpd = makeFlight([{ V: 7.0, dur: 600 }], { seed: 13, noSpeed: true });
var r5 = LAT.analyze(noSpd, 0, lastT(noSpd));
check(Number.isFinite(r5.Tmed) && Math.abs(r5.Tmed / truePeriod(7.0) - 1) < 0.15 && r5.nSpeed === 0 && r5.speedReason === '速さの記録が無い',
      '速さが無いと周期だけ（' + (r5.Tmed || NaN).toFixed(2) + ' 秒・正しくは ' + truePeriod(7.0).toFixed(2) + '）');

// ---- 6) 記録が空いた所をまたがない ----
var gapped = makeFlight([{ V: 7.0, dur: 600 }], { seed: 17, gap: [290, 300] });
var r6 = LAT.analyze(gapped, 0, lastT(gapped));
check(r6.windows.length > 0 && !r6.windows.some(function (w) { return w.t0 < 300 && w.t1 > 290; }), '記録の空き（290〜300 秒）をまたぐ窓を作らない');

// ---- 7) 短い・止まっている ----
var short = makeFlight([{ V: 7.0, dur: 25 }], { seed: 3 });
check(!!LAT.analyze(short, 0, lastT(short)).reason, '30 秒より短いと理由を返す');
var slow = makeFlight([{ V: 2.0, dur: 300 }], { seed: 4 });
var r7 = LAT.analyze(slow, 0, lastT(slow));
check(r7.windows.length === 0 && /直進が無い/.test(r7.reason), '対地 3 m/s 未満だけなら窓を作らない（' + r7.reason + '）');

// ---- 8) 減衰の強い窓は周期が決まらないので使わない（窓の ζ は小さめに出るので、外れるのは一部）----
var damped = makeFlight([{ V: 7.0, dur: 600 }], { seed: 19, zeta: 0.85 });
var r8 = LAT.analyze(damped, 0, lastT(damped));
var nDamp = r8.windows.filter(function (w) { return /減衰が強く/.test(w.reason); }).length;
check(nDamp > 0 && !r8.windows.some(function (w) { return w.ok && w.zeta > LAT.DEF.maxZeta; }),
      'ζ ' + LAT.DEF.maxZeta + ' を超える窓は「減衰が強い」で外す（' + nDamp + ' / ' + r8.windows.length + '）');

// ---- 9) 同じ入力なら毎回同じ答え（ブートストラップの乱数を固定）----
var r1b = LAT.analyze(wide, 0, lastT(wide));
check(r1b.vwcLo === r1.vwcLo && r1b.vwcHi === r1.vwcHi, '開き直しても 90% の幅が変わらない');

print(nFail === 0 ? 'ALL PASS' : ('FAILED ' + nFail));
