// ============================================================
// File    : tools/repons/test/settings_119_test.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : 1.19 の本体（目的地の一覧の行を送らず、destcsv.* を UNKNOWN_KEY で断る）を模して、本体設定の
//           取得・表示・保存・取り消しが通るか。run_dest_tests.py が serial_stubs.js → ../serial.js →
//           ../settings_editor.js → ../dest_editor.js → これ の順に jsc で読む。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-07
// ============================================================
var fails = 0;
function ok(n, c) { if (!c) { fails++; print('NG   ' + n); } else print('OK   ' + n); }
var __getEl = document.getElementById;
document.getElementById = function (id) { return id === 'tas-curve-canvas' ? null : __getEl(id); };
serialWriter = {}; ponsReady = true;

var DEV = { log: [], saved: [], vals: {} };
var DESTS = ['PLATHOME', 'N_PILON', 'S_PILON', 'TAKESHIMA', 'KASAOKA03', 'KASAOKA21', 'SHIRAHAMA34', 'SHIRAHAMA16', 'KARASU30'];
PONS_SETTINGS_SCHEMA.forEach(function (s) { if (s.type !== 'latlon') DEV.vals[s.key] = s.key === 'destination' ? 'PLATHOME' : s.defaultVal; });
function later(l) { Promise.resolve().then(function () { handleSerialLine(l); }); }
sendSerialLine = function (str) {
  DEV.log.push(str);
  if (str === 'PONS:SETTINGS_GET') {
    Promise.resolve().then(function () {
      Object.keys(DEV.vals).forEach(function (k) { handleSerialLine('PONS:SETTING,' + k + ',' + DEV.vals[k] + ',1'); });
      DESTS.forEach(function (d) { handleSerialLine('PONS:DEST,' + d); });
      handleSerialLine('PONS:SETTINGS_END');
    });
  } else if (str.indexOf('PONS:SETTINGS_SET,') === 0) {
    var kv = str.substring(18), c = kv.indexOf(':'), k = kv.substring(0, c), v = kv.substring(c + 1);
    if (k in DEV.vals) { DEV.vals[k] = v; later('PONS:SETTINGS_OK,' + k + ',' + v); }
    else later('PONS:SETTINGS_ERR,UNKNOWN_KEY,' + k);
  } else if (str.indexOf('PONS:SETTINGS_SAVE') === 0) {
    DEV.saved.push(str); later('PONS:SETTINGS_SAVED,OK');
  }
  return Promise.resolve();
};

requestPonsSettings(true); drainMicrotasks();
ok('1.19: 取得できる', settingsState.loaded && settingsState.orig.destination === 'PLATHOME' && settingsState.destinations.length === DESTS.length);
ok('1.19: 目的地の一覧は編集させない', !destEditable() && computeSettingsDiffs().length === 0);
settingsState.activeCat = 'all'; renderSettingsBody();
var body = document.getElementById('settings-body').innerHTML;
ok('1.19: 「すべて」に赤い箱を出さず、1.20 からと知らせる', /ファーム 1\.20 から/.test(body) && !/全部受け取れませんでした/.test(body));
['all', 'nav', 'dests', 'course', 'basic'].forEach(function (c) {
  settingsState.activeCat = c;
  try { renderSettingsBody(); ok('1.19: 画面「' + c + '」', true); } catch (e) { ok('1.19: 画面「' + c + '」 ' + e, false); }
});

settingsState.draft.destination = 'KASAOKA21';
settingsState.draft.airspeed_weight_kg = '90.5';
ok('1.19: 保存の前の間違いなし', Object.keys(validateAllDrafts().errors).length === 0);
__alerts.length = 0; DEV.log.length = 0;
commitSettingsToPons(); for (var i = 0; i < 20; i++) drainMicrotasks();
ok('1.19: SAVE まで行く', DEV.saved.length === 1 && DEV.log.indexOf('PONS:SETTINGS_SET,destination:KASAOKA21') >= 0);
ok('1.19: エラーが出ない', __alerts.length === 1 && /保存しました/.test(__alerts[0]));
ok('1.19: 取り直して新しい値', settingsState.orig.destination === 'KASAOKA21');
undoLastSavedSettings();
ok('1.19: 直前の保存の取り消し', settingsState.draft.destination === 'PLATHOME');
revertSettingsDraft();
ok('1.19: 下書きを戻す', settingsState.draft.destination === 'KASAOKA21');
resetSettingsState(true);
print(fails === 0 ? 'ALL PASS' : (fails + ' FAILED'));
