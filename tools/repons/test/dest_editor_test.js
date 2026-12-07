// ============================================================
// File    : tools/repons/test/dest_editor_test.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : dest_editor.js（本体設定の「目的地（destinations.csv）」）の試験。run_dest_tests.py が
//           serial_stubs.js → ../serial.js → ../settings_editor.js → ../dest_editor.js → （VECTORS）→ これ の順に jsc で読む。
//           行の判定は tools/destcsv_test/vectors.txt（本体の src/dest_csv_rules.h と同じ例）。
//           保存の手順で送った命令（CMD）と、書くはずの中身（WANT）・作った行（CANON）を出し、run_dest_tests.py が本体の C++ に通して突き合わせる。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-07
// ============================================================
var fails = 0;
function ok(name, cond) { if (!cond) { fails++; print('NG   ' + name); } else print('OK   ' + name); }
function eq(name, got, want) {
  var g = JSON.stringify(got), w = JSON.stringify(want);
  if (g !== w) { fails++; print('NG   ' + name + ': ' + g + ' / 期待 ' + w); } else print('OK   ' + name);
}
function hex(s) {
  var u = new TextEncoder().encode(s), h = '';
  for (var i = 0; i < u.length; i++) h += (u[i] < 16 ? '0' : '') + u[i].toString(16).toUpperCase();
  return h;
}

// 画面の部品（canvas は無い扱い）
document.addEventListener = function () {};
var __getEl = document.getElementById;
document.getElementById = function (id) { return id === 'tas-curve-canvas' ? null : __getEl(id); };

var FLASH = [['PLATHOME', 35.294222, 136.254333], ['N_PILON', 35.377878, 136.189907], ['S_PILON', 35.274220, 136.136183],
             ['TAKESHIMA', 35.296584, 136.178054], ['KASAOKA03', 34.472800, 133.487096], ['KASAOKA21', 34.478052, 133.490195],
             ['SHIRAHAMA34', 33.659901, 135.358343], ['SHIRAHAMA16', 33.670847, 135.352818]];

// 本体の SETTINGS_GET を模す（lines: 行の配列。null は LONG。info: SD の状態。null なら目的地の行が届かなかった）
function feedGet(lines, info, opt) {
  opt = opt || {};
  resetSettingsState(false);
  settingsState.loading = true;
  settingsState.rxVals = {}; settingsState.rxInFile = {}; settingsState.rxDests = []; settingsState.rxPilonRuntime = {};
  destOnGetStart();
  handleSettingsSerialLine('PONS:SETTING,destination,' + (opt.dest || 'KARASU12') + ',1');
  handleSettingsSerialLine('PONS:SETTING,navigation_mode,AUTO10K,1');
  FLASH.forEach(function (f) { handleSettingsSerialLine('PONS:DEST,' + f[0]); });
  if (info !== null) {
    FLASH.forEach(function (f) { handleSettingsSerialLine('PONS:DEST_FLASH,' + f[0] + ',' + f[1].toFixed(6) + ',' + f[2].toFixed(6)); });
    handleSettingsSerialLine('PONS:DESTCSV_INFO,' + (info === undefined ? 1 : info) + ',92,63,20');
    if (info !== -1) {
      lines.forEach(function (l) {
        // serial.js は行の前後の空白を落として渡す
        handleSettingsSerialLine((l === null ? 'PONS:DESTCSV_LONG,XXXX' : 'PONS:DESTCSV_LINE,' + l).trim());
      });
      if (!opt.noEnd) handleSettingsSerialLine('PONS:DESTCSV_END,' + lines.length + ',' + (opt.truncated ? 1 : 0));
    }
  }
  handleSettingsSerialLine('PONS:SETTINGS_END');
}
function rowByName(n) { return destState.rows.filter(function (r) { return r.kind === 'entry' && String(r.name).trim() === n; })[0]; }

// ---- 1) 行の判定（本体と同じ例）----
(function () {
  destState.flash = []; destState.lineMax = 63; destState.nameMax = 20; destState.maxEntries = 92;
  var bad = 0;
  VECTORS.forEach(function (v) {
    var r = destRowFromLine(v[1]);
    destState.rows = [r];
    var e = destRowErrors()[r.id];
    var kind = r.kind === 'blank' ? 'blank' : (r.kind === 'long' || e) ? 'bad' : r.kind;
    if (kind !== v[0]) { bad++; print('NG   行の判定「' + v[1] + '」: ' + kind + ' / 期待 ' + v[0] + (e ? '（' + e + '）' : '')); }
    // Re:PONS が送る形（前後の空白を落とす）。run_dest_tests.py が本体の判定に通す
    if (kind !== 'bad') print('CANON ' + kind + '\t' + destLineOfRow(r));
  });
  // 前後・カンマの前後の空白は Re:PONS が落とす（本体は落とした形だけを受ける）
  ['  KARASU30 , 34.6 , 136.5  ', 'A ,1,1', '   # 注記'].forEach(function (l) {
    var r = destRowFromLine(l);
    destState.rows = [r];
    ok('空白を落とす「' + l + '」', !destRowErrors()[r.id]);
    print('CANON ' + r.kind + '\t' + destLineOfRow(r));
  });
  ok('行の判定（' + VECTORS.length + ' 例）', bad === 0);
  if (bad) fails++;
})();

// ---- 2) 取得したばかりは「変更なし」。空白の違い・内蔵と同じ名前の行があっても ----
feedGet(['# my points', 'KARASU30, 34.637687662443454 ,136.54683161103168', '', 'KARASU12,34.638526733243886,136.54426302285913',
         'KASAOKA03,34.47279970618015,133.48709625574276', '']);
ok('直せる', destEditable());
eq('内蔵 8 件', destState.flash.length, 8);
eq('行', destState.rows.map(function (r) { return r.kind; }), ['comment', 'entry', 'blank', 'entry', 'entry', 'blank']);
ok('取得したばかりは変更なし', !destHasChanges());
eq('差分なし', computeSettingsDiffs().filter(function (d) { return d.schema.type === 'destcsv'; }).length, 0);
ok('内蔵と同じ名前の行に印', /内蔵の KASAOKA03/.test(destRowErrors()[rowByName('KASAOKA03').id] || ''));
eq('触っていなければ保存を止めない', destErrors(), {});
ok('画面が描ける', /KARASU30/.test(destPanelHtml()) && /FLASH/.test(destPanelHtml()));

// ---- 3) 消す・足す・座標を変える ----
destDeleteRow(rowByName('KASAOKA03').id);   // confirm はスタブで false → 名前のある行は消さない
ok('確認で「いいえ」なら消さない', !!rowByName('KASAOKA03'));
confirm = function () { return true; };
destDeleteRow(rowByName('KASAOKA03').id);
ok('消せる', !rowByName('KASAOKA03'));
destAddRow();
var nr = destState.rows.filter(function (r) { return r.kind === 'entry'; }).pop();
destOnInput(nr.id, 'name', ' NEWPT ');
destOnInput(nr.id, 'lat', '35.1');
destOnInput(nr.id, 'lon', ' 136.2');
destOnInput(rowByName('KARASU30').id, 'lat', '34.637700');
ok('変更あり', destHasChanges());
var dd = computeSettingsDiffs().filter(function (d) { return d.schema.type === 'destcsv'; })[0];
ok('差分の 1 行', !!dd && /足す: NEWPT/.test(dd.newVal) && /消す: KASAOKA03/.test(dd.newVal) && /座標を変える: KARASU30/.test(dd.newVal));
eq('差分の変更前', dd && dd.oldVal, '3 件');
eq('間違いなし', validateAllDrafts().errors, {});
settingsState.activeCat = 'nav'; renderSettingsBody();
var navHtml = document.getElementById('settings-body').innerHTML;
ok('足したばかりの目的地は「目的地」の選択肢に出さない（再起動してから選ぶ）', /<option value="SHIRAHAMA16"/.test(navHtml) && !/<option value="NEWPT"/.test(navHtml));
ok('再起動を促す', validateAllDrafts().warnings.some(function (w) { return /次の起動まで使われません/.test(w); }));

// 内蔵と同じ名前（大文字・小文字）・上の行と同じ名前・形の違い → 保存させない
destAddRow();
var r2 = destState.rows.filter(function (r) { return r.kind === 'entry'; }).pop();
destOnInput(r2.id, 'name', 'kasaoka21'); destOnInput(r2.id, 'lat', '34.4'); destOnInput(r2.id, 'lon', '133.4');
ok('内蔵と同じ名前は保存させない', !!validateAllDrafts().errors.destcsv);
destOnInput(r2.id, 'name', 'karasu12');
ok('上の行と同じ名前は保存させない', /ファイルの 4 行目の KARASU12/.test(destRowErrors()[r2.id] || ''));
destOnInput(r2.id, 'name', 'OK2'); destOnInput(r2.id, 'lat', '34.4.1');
ok('形の違う緯度は保存させない', !!validateAllDrafts().errors.destcsv);
destOnInput(r2.id, 'lat', '134.4'); destOnInput(r2.id, 'lon', '34.4');
ok('緯度の範囲', /−90〜90/.test(destRowErrors()[r2.id] || ''));
destOnInput(r2.id, 'lat', '-34.4'); destOnInput(r2.id, 'lon', '-58.4');
eq('日本の外は止めずに知らせる', [!!validateAllDrafts().errors.destcsv, validateAllDrafts().warnings.some(function (w) { return /日本の外/.test(w); })], [false, true]);
destDeleteRow(r2.id);

// 選んでいる目的地を消すと知らせる
var k12 = rowByName('KARASU12');
var saveK12 = { name: k12.name, lat: k12.lat, lon: k12.lon };
destOnInput(k12.id, 'name', 'KARASU12B');
ok('選んでいる目的地が消える', validateAllDrafts().warnings.some(function (w) { return /KARASU12/.test(w) && /PLATHOME/.test(w); }));
destOnInput(k12.id, 'name', saveK12.name);

// 並べ替え（空行を飛ばして隣と入れ替える）
var before = destState.rows.filter(function (r) { return r.kind !== 'blank'; }).map(function (r) { return r.kind === 'entry' ? r.name.trim() : r.raw; });
destMoveRow(rowByName('KARASU12').id, -1);
var after = destState.rows.filter(function (r) { return r.kind !== 'blank'; }).map(function (r) { return r.kind === 'entry' ? r.name.trim() : r.raw; });
eq('並べ替え', after, [before[0], before[2], before[1]].concat(before.slice(3)));
destMoveRow(rowByName('KARASU12').id, 1);

// ---- 4) 保存の手順（送る命令）。本体の返事は「受けた行をそのまま返す」を模す ----
var sent = [];
sendSettingCmdAndWait = function (cmd) {
  sent.push(cmd);
  var m;
  if (cmd === 'PONS:SETTINGS_SET,destcsv.begin:') return Promise.resolve('PONS:SETTINGS_OK,destcsv.begin,92,63');
  if (cmd === 'PONS:SETTINGS_SET,destcsv.discard:') return Promise.resolve('PONS:SETTINGS_OK,destcsv.discard,');
  if ((m = /^PONS:SETTINGS_SET,destcsv\.line:(.*)$/.exec(cmd))) {
    var n = sent.filter(function (c) { return c.indexOf('destcsv.line:') >= 0; }).length;
    return Promise.resolve(('PONS:SETTINGS_OK,destcsv.line,' + n + ',' + m[1]).trim());
  }
  if ((m = /^PONS:SETTINGS_SET,destcsv\.end:(\d+),(\d+),([0-9A-F]{8})$/.exec(cmd)))
    return Promise.resolve('PONS:SETTINGS_OK,destcsv.end,' + m[1] + ',' + m[2] + ',' + m[3]);
  return Promise.resolve('PONS:SETTINGS_ERR,UNKNOWN_KEY,x');
};
var want = destBuildLines();
var done = null;
destSendStaged({ textContent: '' }).then(function () { done = 'ok'; }, function (e) { done = 'NG ' + e.message; });
drainMicrotasks();
eq('送り終わった', done, 'ok');
eq('begin で始まる', sent[0], 'PONS:SETTINGS_SET,destcsv.begin:');
ok('end で終わる', /^PONS:SETTINGS_SET,destcsv\.end:\d+,3,[0-9A-F]{8}$/.test(sent[sent.length - 1]));
eq('足した行は終わりの空行より前', want, ['# my points', 'KARASU30,34.637700,136.54683161103168', '', 'KARASU12,34.638526733243886,136.54426302285913',
   'NEWPT,35.1,136.2']);
ok('注記と空行を残す', want[0] === '# my points' && want.indexOf('') > 0);
ok('打たれたとおりの文字', want.indexOf('KARASU12,34.638526733243886,136.54426302285913') >= 0 && want.indexOf('NEWPT,35.1,136.2') >= 0 &&
   want.indexOf('KARASU30,34.637700,136.54683161103168') >= 0);
eq('終わりの空行は落とす', want[want.length - 1] !== '', true);
sent.forEach(function (c) { print('CMD ' + c); });
print('WANT ' + hex(want.map(function (l) { return l + '\n'; }).join('')));

// 本体が途中の行を断ったら止まる
sent = [];
var orig = sendSettingCmdAndWait;
sendSettingCmdAndWait = function (cmd) {
  if (/destcsv\.line:NEWPT/.test(cmd)) { sent.push(cmd); return Promise.resolve('PONS:SETTINGS_ERR,SAME_NAME,destcsv.line'); }
  return orig(cmd);
};
done = null;
destSendStaged({ textContent: '' }).then(function () { done = 'ok'; }, function (e) { done = e.message; });
drainMicrotasks();
ok('断られたら止まる', /受け付けませんでした（内蔵か上の行と同じ名前）/.test(done || ''));
ok('断られたあとは送らない', !/destcsv\.end/.test(sent[sent.length - 1]));
sendSettingCmdAndWait = orig;
// 本体の返事が送った行と違えば止まる（行が化けた）
sent = [];
sendSettingCmdAndWait = function (cmd) {
  if (/destcsv\.line:NEWPT/.test(cmd)) return Promise.resolve('PONS:SETTINGS_OK,destcsv.line,99,NEWPT,35.1,136.3');
  return orig(cmd);
};
done = null;
destSendStaged({ textContent: '' }).then(function () { done = 'ok'; }, function (e) { done = e.message; });
drainMicrotasks();
ok('返事が違えば止まる', /受け付けませんでした/.test(done || ''));
sendSettingCmdAndWait = orig;

// 戻す
destRevert();
ok('目的地の変更を破棄', !destHasChanges());

// ---- 5) 新しいファイル（無い）----
feedGet([], 0);
ok('ファイル無しは変更なし', !destHasChanges());
destAddRow();
var r3 = destState.rows[destState.rows.length - 1];
destOnInput(r3.id, 'name', 'KARASU30'); destOnInput(r3.id, 'lat', '34.637687662443454'); destOnInput(r3.id, 'lon', '136.54683161103168');
sent = [];
done = null;
destSendStaged({ textContent: '' }).then(function () { done = 'ok'; }, function (e) { done = e.message; });
drainMicrotasks();
eq('新しいファイル', [done, sent.length, sent[1]], ['ok', 3, 'PONS:SETTINGS_SET,destcsv.line:KARASU30,34.637687662443454,136.54683161103168']);
eq('差分の変更前', computeSettingsDiffs().filter(function (d) { return d.schema.type === 'destcsv'; })[0].oldVal, 'ファイル無し');

// 全部消すと空（本体はファイルを消す）
feedGet(['A,1,1']);
destDeleteRow(destState.rows[0].id);
eq('全部消すと空', destBuildLines(), []);
ok('全部消すのも変更', destHasChanges());

// ---- 6) 長すぎる行・打ち切り・SD なし・受け取れていない ----
feedGet(['A,1,1', null, 'B,2,2']);
ok('長すぎる行があっても、触らなければ変更なし（ほかの設定は保存できる）', !destHasChanges() && !validateAllDrafts().errors.destcsv);
destOnInput(destState.rows[2].id, 'lat', '2.5');
ok('目的地を変えるなら、長すぎる行を消させる', destHasChanges() && !!validateAllDrafts().errors.destcsv);
destOnInput(destState.rows[2].id, 'lat', '2');
ok('戻せば変更なし', !destHasChanges());
destDeleteRow(destState.rows[1].id);
eq('長すぎる行を消すのは変更で、保存できる', [destHasChanges(), validateAllDrafts().errors, destBuildLines()], [true, {}, ['A,1,1', 'B,2,2']]);
feedGet(['A,1,1'], 1, { truncated: true });
ok('打ち切りは直させない', !destEditable() && !destHasChanges() && /400 行/.test(destPanelHtml()));
feedGet(['A,1,1'], 1, { noEnd: true });
ok('END が来なければ直させない', !destEditable() && /全部受け取れませんでした/.test(destPanelHtml()));
feedGet([], -1);
ok('SD なし', !destEditable() && /SD カードが読めない/.test(destPanelHtml()));
feedGet([], null);
ok('目的地の行が届かなければ（1.19）直させない', !destEditable() && !destHasChanges() && /ファーム 1\.20 から/.test(destPanelHtml()) && !/b91c1c/.test(destPanelHtml()));
feedGet(['A,1,1']);
sent = [];
destSendDiscard().then(function () {});
drainMicrotasks();
eq('変えずに保存するときは discard', sent, ['PONS:SETTINGS_SET,destcsv.discard:']);
var origSend = sendSettingCmdAndWait;
sendSettingCmdAndWait = function (cmd) { return Promise.resolve('PONS:SETTINGS_ERR,UNKNOWN_KEY,destcsv.discard'); };
done = null;
destSendDiscard().then(function () { done = 'ok'; }, function (e) { done = e.message; });
drainMicrotasks();
eq('1.19 の本体が discard を知らなくても保存に進む', done, 'ok');
sendSettingCmdAndWait = origSend;

// ---- 7) 上限 ----
var many = [];
for (var i = 0; i < 93; i++) many.push('P' + i + ',35,136');
feedGet(many);
ok('92 件を超えると止める', /92 件まで/.test(destRowErrors()[destState.rows[92].id] || '') && !destRowErrors()[destState.rows[91].id]);

// ---- 8) 長い注記は折り返す ----
destState.lineMax = 63;
var cr = destCommentRows('これはとても長い注記で、本体が 1 行で受けられる 63 バイトを超えるので折り返すはずです。ABCDEFGHIJKLMNOPQRSTUVWXYZ');
ok('折り返し', cr.length >= 2 && cr.every(function (r) { return destUtf8Len(r.raw) <= 63 && r.raw.indexOf('#') === 0; }));
var emo = destCommentRows('🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️');
ok('絵文字を途中で切らない', emo.length >= 2 && emo.every(function (r) { return !/[\uD800-\uDBFF](?![\uDC00-\uDFFF])|(^|[^\uD800-\uDBFF])[\uDC00-\uDFFF]/.test(r.raw) && destUtf8Len(r.raw) <= 63; }) &&
   emo.map(function (r) { return r.raw.replace(/^#\s?/, ''); }).join('') === '🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️🛩️');

print(fails === 0 ? 'ALL PASS' : (fails + ' FAILED'));
