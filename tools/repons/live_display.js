// ============================================================
// File    : tools/repons/live_display.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : ライブ配信の配信の窓（live_display.html）。操作の窓（live.html の live_display_link.js）から postMessage で受けた
//           行・状態・設定を live.js（配信の窓の役）へ入れる。描くのは live.js（操作の窓と同じ関数）。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-03
// ============================================================
//
// ★ 設計は docs/pons_live_stream_plan.md §10.9。USB は開かない・PONS に何も送らない。
// ★ 3 秒何も来なければ操作の窓へ「いる？」（hello）を送り、受けた操作の窓がためていた分をまとめて送り直す（この窓を読み直した・
//   操作の窓を読み直した・閉じて開き直したとき）。操作の窓を開き直しても、この窓の opener は古い窓のままなので、
//   「最後に値をくれた窓」を相手として覚える。操作の窓が閉じていたら、最後の画面を灰色にして「操作の窓が閉じています」。
// ★ 受けた値は形を確かめ、合わないものは捨てる（file:// では窓ごとに origin が違うので、相手の中身は読まない）。
// ★ 0.05 秒ごとに操作の窓へ tick を送る。操作の窓は配信中にほかの窓の下に隠れがちで、Mac の Chrome は隠れた窓のタイマーを
//   1 秒に 1 回（5 分たつと 1 分に 1 回）まで間引く。そのままだとデモ・記録の再生が止まって NO SIGNAL になる。
(function (global) {
  'use strict';
  const MSG = 'pons-live-display';   // メッセージの印（live_display_link.js と同じ。run_live_tests.py が照合する）
  const ALIVE_MS = 3000;
  const HELLO_MS = 1000;
  const TICK_MS = 50;                // 操作の窓へ送る tick（操作の窓の再生を進める・つなぎ直しのタイマーと同じ間隔）
  const MAX_ITEMS = 500000;          // 1 通の上限（壊れた・偽のメッセージで固まらないように。長い配信でも行は 1 秒に数本）

  const S = { src: null, lastMsgAt: -Infinity };
  const perfNow = () => ((typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now());
  const A = () => (global.PonsLive && global.PonsLive.display) || null;

  // 操作の窓からのメッセージ。正しい形なら true（そのときだけ「つながっている」に数える）
  function handle(d) {
    const a = A();
    if (!a || !d || typeof d !== 'object' || d.k !== MSG) return false;
    switch (d.type) {
      case 'sync':
        if (!Array.isArray(d.items) || d.items.length > MAX_ITEMS) return false;
        a.sync(d.items, d.status, d.cfg, d.pause);
        return true;
      case 'batch':
        if (!Array.isArray(d.items) || d.items.length > MAX_ITEMS) return false;
        for (const it of d.items) a.item(it);
        return true;
      case 'alive':
        a.status(d.s);
        return true;
      case 'place':
        // 新しく開いたとき、操作の窓が帯に縮んだらその真下へ（自分で動く。スクリプトで開いた窓だけ動ける）
        if (typeof d.x === 'number' && typeof d.y === 'number' && Number.isFinite(d.x) && Number.isFinite(d.y)) {
          try { global.moveTo(Math.round(d.x), Math.round(d.y)); } catch (e) {}
        }
        return true;
      default:
        return false;
    }
  }
  function opClosed() {
    try {
      const s = S.src || global.opener;
      return !s || s.closed;
    } catch (e) { return false; }
  }
  function sendHello() {
    for (const w of [S.src, global.opener]) {
      try {
        if (w && w !== global && !w.closed) { w.postMessage({ k: MSG, type: 'hello' }, '*'); return; }
      } catch (e) {}
    }
  }
  function onMessage(ev) {
    if (!handle(ev.data)) return;
    S.lastMsgAt = perfNow();
    if (ev.source && ev.source !== global) S.src = ev.source;
    const a = A();
    if (a) a.mir.opAlive = true;
  }
  function tick() {
    if (perfNow() - S.lastMsgAt > ALIVE_MS) sendHello();
    const a = A();
    // 黙っているだけ（隠れた窓でタイマーが間引かれた・受信機の途切れ）は灰色にしない。閉じたときだけ
    if (a) a.mir.opAlive = !opClosed();
  }
  // 操作の窓の 0.05 秒ごとの処理を、この窓のタイマーで進める（操作の窓は配信中に隠れがちで、隠れた窓のタイマーはブラウザに
  // 間引かれる。この窓は OBS で取り込んでいて見えているので間引かれない）。つながってから（値をくれた窓へ）だけ送る
  function sendTick() {
    const w = S.src;
    try { if (w && w !== global && !w.closed) w.postMessage({ k: MSG, type: 'tick' }, '*'); } catch (e) {}
  }
  function init() {
    global.addEventListener('message', onMessage);
    sendHello();
    setInterval(tick, HELLO_MS);
    setInterval(sendTick, TICK_MS);
  }

  global.LiveDisplay = { handle, MSG };
  if (typeof document !== 'undefined' && document.getElementById) {
    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
    else init();
  }
})(typeof window !== 'undefined' ? window : globalThis);
