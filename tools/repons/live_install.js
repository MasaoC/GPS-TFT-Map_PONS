// ============================================================
// File    : tools/repons/live_install.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : ライブの操作の窓（live.html）をアプリとして入れる（PWA。docs/pons_live_stream_plan.md §10.10）。
//           ブラウザが「入れられる」と知らせたとき（beforeinstallprompt）だけ「📥 アプリとして入れる」を出す。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-07
// ============================================================
//
// ★ アプリの窓にはアドレスの欄が無い。そこから開いた配信の窓・グラフの窓（live_display.html・live_graph.html）も
//   live.webmanifest の scope（"./live" で始まるページ）に入るので、アプリの窓で開く＝OBS で上を切り落とさなくてよい。
// ★ manifest は https（GitHub Pages）で開いたときだけ付ける（live.html の頭）。file:// では付けない
//   （読めずにエラーが出るだけで、アプリとしても入れられない）。そのときボタンは出ない。
// ★ service worker は置かない。置くと古い版の live*.js を出し続けるおそれがある（版は ?v= で毎回読み直している）。
//   いまの Chrome・Edge（パソコン）は service worker が無くても入れられる。代わりにオフラインではアプリの窓も開かない
//   （ネットが無い所では、今までどおりダウンロードした live.html を file:// で開く）。
// ★ ポップアップの窓（Re:PONS の「📡 ライブ配信」で開いた操作の窓）にはアドレスの欄の入れるアイコンが出ないので、ボタンで入れる。
//   入れるとアプリの窓が別に開く。USB のポートは 1 つの窓でしか開けないので、もとのポップアップは閉じてもらう。
(function (global) {
  'use strict';
  const doc = global.document;
  let deferred = null;     // beforeinstallprompt の出来事（prompt() は 1 回しか使えない）
  let installed = false;

  function isApp() {
    try {
      return ['standalone', 'window-controls-overlay', 'minimal-ui', 'fullscreen']
        .some((m) => global.matchMedia('(display-mode: ' + m + ')').matches);
    } catch (e) { return false; }
  }
  function el(id) { return doc.getElementById(id); }
  function refresh() {
    const b = el('btn-install');
    if (b) b.hidden = !(deferred && !installed && !isApp());
  }
  function say(text) {
    const h = el('install-status');
    if (h) { h.textContent = text; h.hidden = !text; }
  }

  global.addEventListener('beforeinstallprompt', (e) => {
    e.preventDefault();   // 画面の下の案内（小さい帯）は出さず、ボタンで入れる
    deferred = e;
    refresh();
  });
  global.addEventListener('appinstalled', () => {
    installed = true;
    deferred = null;
    refresh();
    if (!isApp()) say('アプリとして入れました。開いたアプリの窓（アドレスの欄なし）を使い、この窓は閉じてください（USB は 1 つの窓でしかつなげません）。');
  });

  function init() {
    const b = el('btn-install');
    if (!b) return;
    b.addEventListener('click', async () => {
      const e = deferred;
      if (!e) { refresh(); return; }
      deferred = null;   // prompt() は同じ出来事で 2 回呼べない
      refresh();
      try {
        await e.prompt();
        const r = await e.userChoice;
        if (r && r.outcome === 'dismissed') say('');   // 断ったら、ブラウザがまた知らせたときにボタンを出す
      } catch (err) {
        say('入れられませんでした。ブラウザのメニュー（︙ や …）の「アプリとしてインストール」からも入れられます。');
      }
    });
    refresh();
  }
  if (doc.readyState === 'loading') doc.addEventListener('DOMContentLoaded', init);
  else init();

  global.LiveInstall = { isApp };
})(typeof window !== 'undefined' ? window : globalThis);
