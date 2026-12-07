// ============================================================
// File    : tools/repons/live_display_link.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : ライブ配信の操作の窓（live.html）の「📺 配信の窓」。配信の窓（live_display.html）を開き、live.js が読んだ行を
//           同じ順で postMessage で渡す。リセットからの行・状態・航跡を消した印をためておき、配信の窓がつながったときに
//           まとめて送る（途中で開いた配信の窓にも、接続のはじめに一度しか来ない目的地・地図・パイロンと、航跡が出るように）。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-07
// ============================================================
//
// ★ 設計は docs/pons_live_stream_plan.md §10.9。配信の窓は USB を開かない（行はこの窓から渡すだけ）。
// ★ live.js からは try/catch の付いた displayHook() を通して呼ばれる。ここで例外が出ても、ライブの描画・接続・記録は止まらない。
//   このファイルが読めなかったときも、live.js はそのまま動く（LiveDisplayLink が無ければ何もしない）。
// ★ 時刻は窓をまたぐので、「何 ms 前に受けた行か」（ago）で渡す（窓ごとに performance.now() の元が違う）。
// ★ 渡す順番を変えない。状態（ポートを開いているか・LIVE か・デモか再生か・終わったか）は、変わったところで行と同じ列に入れる
//   （行より後に写すと、配信の窓が受け始めの LT を捨てる）。一時停止は止めていた分のずらし方つきで渡す。
// ★ 配信の窓は 0.05 秒ごとに tick を送ってくる。受けたら live.js の 0.05 秒ごとの処理（再生を進める・つなぎ直し）を呼ぶ
//   （配信中は操作の窓が隠れがちで、隠れた窓のタイマーはブラウザに間引かれる。見えている配信の窓のタイマーは間引かれない）。
// ★ 窓を開くのは「📺」のボタンと、開いておく設定（既定 ON）のときの自動（操作の窓を開いたとき・「🎬 デモ」を押したとき）と、
//   「🔌 接続」でポートを選んだあと（openOnConnect。2026-12-07〜。閉じていても開く）。ポートを選ぶ窓はクリックの直後でないと開けないので、
//   窓を開くのは必ず選んだあと。選んでいる間にクリックの直後が切れてブラウザに止められることがあるので、止められたら「常に許可」を案内する。
(function (global) {
  'use strict';
  const MSG = 'pons-live-display';      // メッセージの印（live_display.js と同じ。run_live_tests.py が照合する）
  const WIN_NAME = 'pons_live_display';
  const PREF_KEY = 'pons_live_display'; // 開いておくか（'1' / '0'。📺 のボタンで最後に選んだほう。既定は開く）

  // log: リセットからの行・状態・航跡を消した印（つながったときにまとめて送る）。q: まだ送っていない分（1 回の処理ごとにまとめて送る）
  const D = { win: null, log: [], q: [], flushQueued: false, want: true, blocked: false, lastOpen: null, place: null, placeNew: false, helloSeen: false,
    lastPostAt: -Infinity };
  // ためる上限。超えたら、配信の窓の状態に要らない古い行（LN・LS・受信機の行でないもの）を捨てる（最近の LOG_TAIL 行と、地図・目的地・
  // パイロンの LIVE の行・航跡の LT・状態・航跡を消した印は残す）。一日つないでも数十 MB にならない・配信の窓の 1 通の上限（50 万）を超えない
  let LOG_MAX = 40000, LOG_TAIL = 1000;
  const LT_KEEP = 20000;   // それでも多いとき（LT が 4 万本＝約 11 時間）に残す LT（航跡は最近の 500 点＝長くても約 2 時間ぶん）
  // 操作の窓のパネルの幅。配信の窓を開いている間は枠を 3 列に並べた低い帯（その下に配信の窓とグラフの窓を置く）、
  // 閉じている間は画面の右に 2 列。どちらも高さは中身に合わせる（2026-12-03。大きいままだと配信の窓を隠した）
  const PANEL_W_OPEN = 940, PANEL_W_CLOSED = 640;
  const perfNow = () => ((typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now());
  const api = () => global.PonsLive;

  function post(msg) {
    const w = D.win;
    if (!w) return;
    try {
      if (w.closed) { D.win = null; refreshUi(); return; }
      w.postMessage(Object.assign({ k: MSG }, msg), '*');
      D.lastPostAt = perfNow();
    } catch (e) {}
  }
  const wire = (it, now) => (it.k === 'line' ? { k: 'line', line: it.line, ago: Math.max(0, now - it.at) } : it);
  function queue(it) {
    D.q.push(it);
    if (!D.flushQueued) {
      D.flushQueued = true;
      Promise.resolve().then(flush);   // いまの処理（読んだかたまり・再生の 1 歩）が終わったら 1 通にまとめて送る
    }
  }
  function flush() {
    D.flushQueued = false;
    const items = D.q;
    D.q = [];
    if (!D.win || !items.length) return;
    const now = perfNow();
    post({ type: 'batch', items: items.map((it) => wire(it, now)) });
  }
  const statusNow = () => { const a = api(); return (a && a.mirrorStatus) ? a.mirrorStatus() : null; };
  const cfgNow = () => { const a = api(); return (a && a.cfgSnapshot) ? a.cfgSnapshot() : null; };
  function pauseNow() {
    const a = api(), p = a && a.st && a.st.player;
    return (p && p.paused) ? { paused: true, ago: Math.max(0, perfNow() - p.pausedAt) } : { paused: false, ago: 0 };
  }

  // ---- live.js から（displayHook）----
  function line(l, at) {
    // ★ ためる方と送る方は別のものにする。続けたとき（pause）にためた方の時刻だけをずらすので、同じものだと、まだ送っていない行の
    //   時刻までずれて、配信の窓が受けたあとにもう一度ずらす（2 回ずれる）
    D.log.push({ k: 'line', line: l, at });
    queue({ k: 'line', line: l, at });
    if (D.log.length > LOG_MAX) compact();
  }
  const keepLine = (t) => t.startsWith('PONS:LT,') || t.startsWith('PONS:LIVE,');
  function compact() {
    const cut = D.log.length - LOG_TAIL;
    D.log = D.log.filter((it, i) => i >= cut || it.k !== 'line' || keepLine(it.line));
    if (D.log.length > LOG_MAX) {
      // 古い LT から捨てる（新しい LT_KEEP 本と、最近の分・LT 以外は残す）
      let lt = 0;
      for (const it of D.log) if (it.k === 'line' && it.line.startsWith('PONS:LT,')) lt++;
      let drop = lt - LT_KEEP;
      const cut2 = D.log.length - LOG_TAIL;
      D.log = D.log.filter((it, i) => {
        if (drop > 0 && i < cut2 && it.k === 'line' && it.line.startsWith('PONS:LT,')) { drop--; return false; }
        return true;
      });
    }
  }
  function reset() {
    D.log = [];
    queue({ k: 'reset' });
  }
  function status() {
    const s = statusNow();
    if (!s) return;
    const it = { k: 'status', s };
    D.log.push(it);
    queue(it);
  }
  function pause(paused, d) {
    const dd = (typeof d === 'number' && Number.isFinite(d)) ? d : 0;
    // 続けたら、ためた行の時刻も操作の窓と同じだけずらす（あとでつながった配信の窓が同じ時間差で読み直せるように）
    if (!paused) for (const it of D.log) if (it.k === 'line') it.at += dd;
    queue({ k: 'pause', paused: !!paused, d: dd });
  }
  function clearTrack() {
    const it = { k: 'clearTrack' };
    D.log.push(it);
    queue(it);
  }
  function cfg(c) {
    queue({ k: 'cfg', cfg: c });
  }
  // つながった・つながり直した: ためた分をまとめて送る。★ まだ送っていない分（q）はためた分（log）に入っているので捨てる
  //   （両方送ると配信の窓が同じ行を 2 回読む）。設定と一時停止は今の値で送る
  function sync() {
    D.q = [];
    if (!D.win) return;
    const now = perfNow();
    post({ type: 'sync', items: D.log.map((it) => wire(it, now)), status: statusNow(), cfg: cfgNow(), pause: pauseNow() });
  }

  // ---- 窓 ----
  function isOpen() {
    try { return !!(D.win && !D.win.closed); } catch (e) { return false; }
  }
  // 配信の窓の大きさ（操作の窓の画面の canvas と同じ。live.js の fitWindow と同じ計算）
  function screenSize() {
    const c = (typeof document !== 'undefined') ? document.getElementById('screen') : null;
    const dpr = global.devicePixelRatio || 1;
    return c ? { w: Math.round(c.width / dpr), h: Math.round(c.height / dpr) } : { w: 480, h: 700 };
  }
  function version() {
    try { return new URLSearchParams(global.location.search).get('v') || String(Date.now()); } catch (e) { return String(Date.now()); }
  }
  function openWin() {
    if (isOpen()) { try { D.win.focus(); } catch (e) {} return true; }
    const s = screenSize();
    let feat = `popup,width=${Math.max(200, s.w)},height=${Math.max(200, s.h)}`;
    try {
      // ひとまず操作の窓の下に開く。操作の窓が帯に縮んだら（fitOperator）、その真下へ配信の窓に動いてもらう（place）
      const x = Math.round(global.screenX), y = Math.round(global.screenY + 360);
      if (Number.isFinite(x) && Number.isFinite(y)) feat += `,left=${x},top=${y}`;
    } catch (e) {}
    let w = null;
    // ★ まず名前だけで探す（live_launcher.js と同じ）。URL を付けて開くと、開いている配信の窓まで読み直してしまう
    try { w = global.open('', WIN_NAME, feat); } catch (e) { w = null; }
    if (!w) return false;   // ブラウザがポップアップを止めた
    let blank;
    try { blank = (w.location.href === 'about:blank'); }
    catch (e) { blank = false; }   // 中を見られない（file:// で開いた配信の窓など）＝もう開いている
    if (blank) w.location.href = 'live_display.html?v=' + encodeURIComponent(version());
    // 新しく開いた窓だけ置き直す（前から開いていた窓は、ユーザーが並べた場所のまま）
    if (blank) { D.placeNew = true; D.helloSeen = false; D.place = null; }
    D.win = w;
    // 前から開いていた窓へは、すぐまとめて送る。新しく開いた窓は読み込み中で受け取れないので、読み終えて送ってくる hello への返事で送る
    sync();
    return true;
  }
  function onMessage(ev) {
    const d = ev.data;
    if (!d || typeof d !== 'object' || d.k !== MSG) return;
    // 配信の窓からの tick: 0.05 秒ごとの処理（再生を進める・つなぎ直し）を呼ぶ。隠れたこの窓のタイマーが間引かれても止めない。
    //   つないでいる配信の窓からだけ受ける
    if (d.type === 'tick') {
      if (ev.source && ev.source === D.win) {
        const a = api();
        if (a && a.tick) a.tick();
        // ★ この窓が隠れて 1 秒ごとの alive が間引かれ、受信機の行も来ないと、配信の窓は 3 秒で hello を送り、そのたびにためた分を全部
        //   送り直すことになる（長い配信のあとだと数万行を 3 秒ごとに読み直す）。tick（間引かれない）への返事として alive を返す
        if (perfNow() - D.lastPostAt > 1000) post({ type: 'alive', s: statusNow() });
      }
      return;
    }
    if (d.type !== 'hello') return;
    const src = ev.source;
    if (!src || src === global || typeof src.postMessage !== 'function') return;
    // 配信の窓が読み込みを終えた・この窓が読み直された・閉じて開き直された（配信の窓の opener は古い窓のまま）
    D.win = src;
    D.blocked = false;
    D.helloSeen = true;
    sync();
    sendPlace();
    refreshUi();
  }
  function tick() {
    if (D.win) {
      if (!isOpen()) D.win = null;
      else post({ type: 'alive', s: statusNow() });
    }
    refreshUi();
  }

  // ---- パネル ----
  function refreshUi() {
    if (typeof document === 'undefined') return;
    const b = document.getElementById('btn-display'), h = document.getElementById('display-status');
    const open = isOpen();
    // 配信の窓を開いている間は、この窓の画面を隠す（live.html の CSS。live.js も描かない）。同じ画面を 2 か所に出さない
    if (document.body) document.body.classList.toggle('display-open', open);
    // 開け閉めが変わったら、この窓を中身の大きさに合わせる（大きいままだと配信の窓を隠す。2026-12-03）
    if (open !== D.lastOpen) { D.lastOpen = open; setTimeout(() => fitOperator(open), 50); }
    if (b) b.textContent = open ? '📺 配信を閉じる' : '📺 配信を開く';
    if (h) {
      const blocked = D.blocked && !open;
      h.textContent = blocked ? '配信の窓を自動で開けませんでした（ブラウザが止めました）。「📺 配信を開く」を押してください。アドレスの欄の右に出るポップアップの印で「常に許可」にすると、次から自動で開きます。'
        : open ? '画面は配信の窓に出しています。' : '';
      h.className = 'hint' + (blocked ? ' bad' : '');
    }
  }
  // この窓（操作の窓）を中身の大きさにする。配信の窓を開いている間はパネルだけ、閉じている間は画面＋パネル。
  // パネルを隠しているとき（開発用の ?bare=1）は触らない。スクリプトで開いた窓だけ変えられる
  function fitOperator(open) {
    try {
      const body = document.body, cards = document.querySelector('#panel .cards');
      if (!body || !cards || body.classList.contains('bare')) return;
      const dw = global.outerWidth - global.innerWidth, dh = global.outerHeight - global.innerHeight;
      const c = screenSize();
      const w = open ? PANEL_W_OPEN : c.w + PANEL_W_CLOSED;
      global.resizeTo(w + dw, global.outerHeight);
      // 幅を決めてから（枠の並びが決まってから）高さを測る
      setTimeout(() => {
        try {
          const ch = Math.ceil(cards.getBoundingClientRect().bottom + (global.scrollY || 0) + 10);   // 下へ送っていても中身の高さ
          const maxH = (global.screen && global.screen.availHeight) ? global.screen.availHeight - dh : 2000;
          const h = Math.min(maxH, Math.max(open ? 0 : c.h, ch));
          global.resizeTo(w + dw, h + dh);
          // 新しく開いた配信の窓は、この帯の真下へ（グラフの窓はその右に開く。live_graph_link.js）
          if (open && D.placeNew) {
            D.placeNew = false;
            D.place = { x: Math.round(global.screenX), y: Math.round(global.screenY + h + dh + 8) };
            sendPlace();
          }
        } catch (e) {}
      }, 50);
    } catch (e) {}
  }
  // 置き場所を配信の窓へ（配信の窓が自分で動く。file:// ではほかの窓を外から動かせない）。読み込みを終えて hello が来てから
  function sendPlace() {
    if (!D.place || !D.helloSeen) return;
    post({ type: 'place', x: D.place.x, y: D.place.y });
    D.place = null;
  }
  // 「🎬 デモ」を押したとき（live.js）。開いておく設定なのに開いていなければ開く。開いたら true（そのクリックではほかの窓を開けない）
  function autoOpen() {
    if (!D.want || isOpen() || typeof document === 'undefined' || !document.getElementById('btn-display')) return false;
    D.blocked = !openWin();
    refreshUi();
    return !D.blocked;
  }
  // 「🔌 接続」でポートを選んだあと（live.js）。前に閉じていても開く（2026-12-07 ユーザー）。
  // ★ ポートを選ぶ窓より先に開くと接続が失敗するので、選んだあとに呼ぶ。ブラウザがポップアップを止めたら案内を出す
  function openOnConnect() {
    if (isOpen() || typeof document === 'undefined' || !document.getElementById('btn-display')) return isOpen();
    D.want = true;
    savePref();
    D.blocked = !openWin();
    refreshUi();
    return !D.blocked;
  }
  function onButton() {
    if (isOpen()) {
      try { D.win.close(); } catch (e) {}
      D.win = null;
      D.want = false;
    } else {
      D.want = true;
      D.blocked = !openWin();
    }
    savePref();
    refreshUi();
  }
  function loadPref() {
    try { const s = localStorage.getItem(PREF_KEY); if (s === '0' || s === '1') D.want = (s === '1'); } catch (e) {}
  }
  function savePref() {
    try { localStorage.setItem(PREF_KEY, D.want ? '1' : '0'); } catch (e) {}
  }
  function init() {
    const b = document.getElementById('btn-display');
    if (!b) return;   // ボタンの無い古い live.html
    b.onclick = onButton;
    loadPref();
    global.addEventListener('message', onMessage);
    setInterval(tick, 1000);
    // ?display=0 / ?display=1 でこの回だけ変える（保存しない。配信の練習・画面の写しを撮るとき）
    let q = null;
    try { q = new URLSearchParams(global.location.search).get('display'); } catch (e) {}
    const auto = (q === '0' || q === '1') ? q === '1' : D.want;
    // ★ live.js の初期化（保存した倍率・?scale= で画面の canvas の大きさを決める）のあとに開く
    if (auto) setTimeout(() => { D.blocked = !openWin(); refreshUi(); }, 0);
    refreshUi();
  }

  global.LiveDisplayLink = {
    line, reset, status, pause, clearTrack, cfg, sync, flush, autoOpen, openOnConnect, isOpen, screenSize, MSG, _D: D,
    _setLimits: (max, tail) => { LOG_MAX = max; LOG_TAIL = tail; },     // 試験用
    _compact: compact,                                                  // 試験用
    _onMessage: onMessage,                                              // 試験用
  };
  if (typeof document !== 'undefined') {
    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
    else init();
  }
})(typeof window !== 'undefined' ? window : globalThis);
