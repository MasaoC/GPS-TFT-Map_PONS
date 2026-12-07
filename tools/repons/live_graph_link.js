// ============================================================
// File    : tools/repons/live_graph_link.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : ライブ配信の窓（live.html）の「📈 グラフの窓」。グラフの窓（live_graph.html）を開き、live.js が受けた LT・LN から
//           グラフに要る値だけを postMessage で渡す。直近 35 秒をためておき、グラフの窓がつながり直したときにまとめて送る。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-07
// ============================================================
//
// ★ 設計は docs/pons_live_stream_plan.md §10.8。グラフの窓は USB を開かない（値はこの窓から渡すだけ）。
// ★ live.js からは try/catch の付いた graphHook() を通して呼ばれる。ここで例外が出ても、ライブの描画・接続・記録は止まらない。
//   このファイルが読めなかったときも、live.js はそのまま動く（LiveGraphLink が無ければ何もしない）。
// ★ 時刻は窓をまたいで比べるので、performance.now() に performance.timeOrigin を足したエポック ms で渡し、
//   どのメッセージにもこの窓の「いま」（now）を載せる。グラフの窓はそれで自分の時計をこの窓の時計に合わせて描く
//   （performance.now() の 0 の位置は窓ごとに違い、timeOrigin も窓（処理）ごとに作ったときの時計で決まるので、
//   Mac のスリープのあとに開いた窓とは、スリープの長さだけずれることがある）。
// ★ 判断はしない。灰色にするかどうかは、グラフの窓が LN（本体の判断）と LT の印をそのまま読んで決める。
// ★ 窓を開くのは「📈」のボタンと、開いておく設定（既定 ON）のときの自動（ライブの窓を開いたとき・「🎬 デモ」を押したとき。
//   デモのボタンは配信の窓が先で、配信の窓を開いたクリックではこちらを開けない）と、「🔌 接続」でポートを選んだあと（openOnConnect。
//   2026-12-07〜。配信の窓の次）。ポートを選ぶ窓より先に窓を開くと接続が失敗するので、必ず選んだあと。止められたら「常に許可」を案内する。
// ★ file:// で開いたときは窓ごとに origin が違うので、相手の窓の中身は読まず、postMessage(…, '*') だけでやりとりする。
(function (global) {
  'use strict';
  const MSG = 'pons-live-graph';      // メッセージの印（live_graph.js と同じ。run_live_tests.py が照合する）
  const KEEP_MS = 35000;              // ためる長さ（グラフの幅 30 秒＋余裕）
  const WIN_NAME = 'pons_live_graph';
  const PREF_KEY = 'pons_live_graph'; // 開いておくか（'1' / '0'。📈 のボタンで最後に選んだほう。既定は開く）
  const SIZE_RATIO = 1.0;             // 開くときの横幅は、配信の窓（画面＋帯）と同じ（2026-12-03 ユーザー。2.5 倍 → 1.5 倍 → 1 倍）

  const L = { win: null, hist: [], paused: false, pausedAt: 0, want: true, blocked: false, mode: null };
  const hasPerf = (typeof performance !== 'undefined') && typeof performance.now === 'function';
  const epoch = (perfMs) => ((hasPerf && performance.timeOrigin) ? performance.timeOrigin : 0) + perfMs;
  const num = (x) => (typeof x === 'number' && Number.isFinite(x)) ? x : null;

  function post(msg) {
    const w = L.win;
    if (!w) return;
    try {
      if (w.closed) { L.win = null; refreshUi(); return; }
      w.postMessage(Object.assign({ k: MSG, now: hasPerf ? epoch(performance.now()) : null }, msg), '*');
    } catch (e) {}
  }
  function trim(now) {
    const lim = epoch(now) - KEEP_MS;
    let i = 0;
    while (i < L.hist.length && L.hist[i].t < lim) i++;
    if (i) L.hist.splice(0, i);
  }

  // LT を受けたとき（live.js の onLT）。v は ltView() の値。at は届いた（記録・デモの再生では、届いたはずの）時刻、
  // now はいまの時刻（どちらもこの窓の performance.now() の基準）。mode は 'live' / 'demo' / 'replay'
  // （グラフの窓が DEMO・記録の再生の札を出す。配信に流しても本物と取り違えないように）
  function frame(seq, v, at, now, mode) {
    L.mode = (mode === 'demo' || mode === 'replay') ? mode : 'live';
    // デモ・記録を途中から始めたときに一度に読む、もう見えない昔の行は送らない・ためない（NaN もここで捨てる）
    if (!(at >= now - KEEP_MS)) return;
    const p = {
      t: epoch(at), seq,
      gs: num(v.gs),
      tas: v.tas.ok ? num(v.tas.mps) : null, tasClamp: !!(v.tas.ok && v.tas.clamped),
      pavg: v.pavg.ok ? num(v.pavg.v) : null,
      alpha: v.alpha.ok ? num(v.alpha.v) : null,
      ln: null,
    };
    L.hist.push(p);
    trim(now);
    post({ type: 'pt', p, mode: L.mode });
  }
  // LN を受けたとき（live.js の onLN）。LN は同じ seq の LT のすぐあとに来る。来なかった点は灰色にしない
  function lnInfo(seq, ln) {
    for (let i = L.hist.length - 1; i >= 0 && i >= L.hist.length - 8; i--) {
      const p = L.hist[i];
      if (p.seq !== seq) continue;
      p.ln = { hdr: ln.hdr, strike: ln.strike, flags: ln.flags };
      post({ type: 'ln', seq, t: p.t, ln: p.ln });
      return;
    }
  }
  // 記録・デモの再生の一時停止（live.js の togglePause）。止めている間はグラフの時計も止め、続けたら止めていた分だけずらす
  function pause(paused, now, shiftMs) {
    let shift = 0;
    if (paused) {
      L.paused = true;
      L.pausedAt = epoch(now);
    } else {
      shift = num(shiftMs) || 0;
      for (const p of L.hist) p.t += shift;
      L.paused = false;
      L.pausedAt = 0;
    }
    post({ type: 'pause', paused: L.paused, at: L.pausedAt, shift });
  }
  // 再生を始めた・やめた（live.js の resetStream）
  function reset() {
    L.hist = [];
    L.paused = false;
    L.pausedAt = 0;
    L.mode = null;
    post({ type: 'reset' });
  }
  function sendHist() {
    post({ type: 'hist', pts: L.hist, paused: L.paused, at: L.pausedAt, mode: L.mode });
  }

  // ---- 窓 ----
  function isOpen() {
    try { return !!(L.win && !L.win.closed); } catch (e) { return false; }
  }
  function openSize() {
    // 配信用にしたときの窓の大きさ（live.js の fitWindow と同じく、画面の canvas の大きさ）から
    const c = (typeof document !== 'undefined') ? document.getElementById('screen') : null;
    const dpr = global.devicePixelRatio || 1;
    const w = c ? c.width / dpr : 480, h = c ? c.height / dpr : 700;
    return { w: Math.max(400, Math.round(w * SIZE_RATIO)), h: Math.max(300, Math.round(h)) };
  }
  function version() {
    try { return new URLSearchParams(global.location.search).get('v') || String(Date.now()); } catch (e) { return String(Date.now()); }
  }
  function openWin() {
    if (isOpen()) { try { L.win.focus(); } catch (e) {} return true; }
    const s = openSize();
    let feat = `popup,width=${s.w},height=${s.h}`;
    try {
      // 操作の窓の右。配信の窓（live_display_link.js）が開いていれば、操作の窓（帯）の下の配信の窓の右
      const D = global.LiveDisplayLink;
      const dOpen = !!(D && D.isOpen && D.isOpen() && D.screenSize);
      const x = Math.round(dOpen ? global.screenX + D.screenSize().w + 16 : global.screenX + global.outerWidth);
      const y = Math.round(dOpen ? global.screenY + global.outerHeight + 8 : global.screenY);
      if (Number.isFinite(x) && Number.isFinite(y)) feat += `,left=${x},top=${y}`;
    } catch (e) {}
    let w = null;
    // ★ まず名前だけで探す（live_launcher.js と同じ）。URL を付けて開くと、開いているグラフの窓まで読み直してしまう
    try { w = global.open('', WIN_NAME, feat); } catch (e) { w = null; }
    if (!w) return false;   // ブラウザがポップアップを止めた
    let blank;
    try { blank = (w.location.href === 'about:blank'); }
    catch (e) { blank = false; }   // 中を見られない（file:// で開いたグラフの窓など）＝もう開いている
    if (blank) w.location.href = 'live_graph.html?v=' + encodeURIComponent(version());
    L.win = w;
    // 前から開いていた窓へは、ためた点をすぐ送る。新しく開いた窓は読み込み中で受け取れないので、読み終えたら送ってくる
    // 「いる？」（hello）への返事で送る
    sendHist();
    return true;
  }
  function onMessage(ev) {
    const d = ev.data;
    if (!d || typeof d !== 'object' || d.k !== MSG || d.type !== 'hello') return;
    const src = ev.source;
    if (!src || src === global || typeof src.postMessage !== 'function') return;
    // グラフの窓が読み込みを終えた・ライブの窓が読み直された・閉じて開き直された（グラフの窓の opener は古い窓のまま）
    L.win = src;
    L.blocked = false;
    sendHist();
    refreshUi();
  }
  function tick() {
    if (L.win) {
      if (!isOpen()) L.win = null;
      else post({ type: 'alive', paused: L.paused, at: L.pausedAt, mode: L.mode });
    }
    refreshUi();
  }

  // ---- パネル ----
  function refreshUi() {
    if (typeof document === 'undefined') return;
    const b = document.getElementById('btn-graph'), h = document.getElementById('graph-status');
    const open = isOpen();
    if (b) b.textContent = open ? '📈 グラフを閉じる' : '📈 グラフを開く';
    if (h) {
      const blocked = L.blocked && !open;
      h.textContent = blocked ? 'グラフの窓を自動で開けませんでした（ブラウザが止めました）。「📈 グラフを開く」を押してください。アドレスの欄の右に出るポップアップの印で「常に許可」にすると、次から自動で開きます。' : '';
      h.className = 'hint' + (blocked ? ' bad' : '');
    }
  }
  // 「🎬 デモ」を押したとき（live.js。配信の窓を開かなかったとき）。開いておく設定なのに開いていなければ開く。
  // ★ ライブの窓を開いた直後の自動はブラウザに止められることが多い（クリックの直後でないため）ので、ここでも開く。
  //   ★ 「🔌 接続」は openOnConnect（ポートを選んだあとに開く。先に窓を開くと選ぶ窓が出ず接続が失敗する）
  function autoOpen() {
    if (!L.want || isOpen() || typeof document === 'undefined' || !document.getElementById('btn-graph')) return;
    L.blocked = !openWin();
    refreshUi();
  }
  // 「🔌 接続」でポートを選んだあと（live.js）。前に閉じていても開く（2026-12-07 ユーザー）。
  // ★ ポートを選ぶ窓より先に開くと接続が失敗するので、選んだあとに呼ぶ。ブラウザがポップアップを止めたら案内を出す
  function openOnConnect() {
    if (isOpen() || typeof document === 'undefined' || !document.getElementById('btn-graph')) return isOpen();
    L.want = true;
    savePref();
    L.blocked = !openWin();
    refreshUi();
    return !L.blocked;
  }
  function onButton() {
    if (isOpen()) {
      try { L.win.close(); } catch (e) {}
      L.win = null;
      L.want = false;
    } else {
      L.want = true;
      L.blocked = !openWin();
    }
    savePref();
    refreshUi();
  }
  function loadPref() {
    try { const s = localStorage.getItem(PREF_KEY); if (s === '0' || s === '1') L.want = (s === '1'); } catch (e) {}
  }
  function savePref() {
    try { localStorage.setItem(PREF_KEY, L.want ? '1' : '0'); } catch (e) {}
  }
  function init() {
    const b = document.getElementById('btn-graph');
    if (!b) return;   // ボタンの無い古い live.html
    b.onclick = onButton;
    loadPref();
    global.addEventListener('message', onMessage);
    setInterval(tick, 1000);
    // ?graph=0 / ?graph=1 でこの回だけ変える（保存しない。配信の練習・画面の写しを撮るとき）
    let q = null;
    try { q = new URLSearchParams(global.location.search).get('graph'); } catch (e) {}
    const auto = (q === '0' || q === '1') ? q === '1' : L.want;
    // ★ live.js の初期化（保存した倍率・?scale= で画面の canvas の大きさを決める）のあとに開く。このファイルの方が先に読まれるので、
    //   すぐ開くと HTML の初期の大きさ（×3）から窓の大きさを決めてしまう
    if (auto) setTimeout(() => { L.blocked = !openWin(); refreshUi(); }, 0);
    refreshUi();
  }

  global.LiveGraphLink = { frame, lnInfo, pause, reset, sendHist, autoOpen, openOnConnect, MSG, KEEP_MS, _L: L };
  if (typeof document !== 'undefined') {
    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
    else init();
  }
})(typeof window !== 'undefined' ? window : globalThis);
