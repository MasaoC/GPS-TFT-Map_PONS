// ============================================================
// File    : tools/repons/dest_editor.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : 本体設定の「目的地（destinations.csv）」。SD の destinations.csv を見る・足す・消す・書き換える
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-12-07
// ============================================================
//
// settings_editor.js の本体設定の画面の 1 カテゴリ（'dests'）。settings_editor.js のあとに読む。
// 本体とのやりとりは docs/pons_webserial_protocol.md §4 (8)。
//   取得: SETTINGS_GET の中の PONS:DEST_FLASH（内蔵）・DESTCSV_INFO・DESTCSV_LINE / _LONG（ファイルの行）・DESTCSV_END
//   保存: destcsv.begin → destcsv.line × 行数 → destcsv.end → SETTINGS_SAVE（変えていなければ destcsv.discard → SAVE）
// ★ 中身を丸ごと送り直す。注記（#）と空行は元の位置に残し、目的地の行は打たれたとおりの文字で書く
//   （無線の目的地の照合 dest_id は名前と座標の文字から作るので、触っていない行を変えない）。
// ★ 反映は本体の次の起動から。受けてよい行の決まりは本体の src/dest_csv_rules.h と同じ（tools/destcsv_test/vectors.txt）。

const DEST_SCHEMA = {
  key: 'destcsv', label: '目的地の一覧（destinations.csv）', cat: 'dests', tier: 'caution', type: 'destcsv',
  defaultVal: '',
  desc: 'SD の destinations.csv。内蔵の 8 件の後ろに足される目的地。',
  caution: '保存しても本体の次の起動まで使われません（保存したら再起動）。機体・予備機・ボートの 3 台で同じにしないと、無線で目的地が合いません。',
};
// 日本のおおまかな範囲（緯度と経度の入れ違い・桁の間違いの見張り。止めはしない）
const DEST_JAPAN_BOX = { latMin: 20, latMax: 46, lonMin: 122, lonMax: 154 };

function destNewRx() { return { info: null, flash: [], lines: [], end: false, truncated: false }; }

const destState = {
  sd: null,             // 1 = ファイルあり・0 = 無し・-1 = SD が読めない・null = 受け取れていない
  complete: false,      // ファイルを終わりまで受け取った（400 行で打ち切っていない）
  maxEntries: 0, lineMax: 0, nameMax: 0,   // PONS:DESTCSV_INFO で受ける
  flash: [],            // 内蔵 [{ name, lat, lon }]
  origLines: [],        // 本体から受けた行（文字そのまま。長すぎる行は null）
  rows: [],             // 下書き [{ id, kind: 'entry'|'comment'|'blank'|'long', name, lat, lon, raw }]
  lastSavedBackup: null,
  nextId: 1,
  rx: destNewRx(),      // SETTINGS_GET の受け取り途中
};

function destResetState() {
  destState.sd = null;
  destState.complete = false;
  destState.flash = [];
  destState.origLines = [];
  destState.rows = [];
  destState.lastSavedBackup = null;
  destState.rx = destNewRx();
}

// ---- 行 ⇔ 下書きの行 ----
function destRowFromLine(line) {
  const id = destState.nextId++;
  if (line === null) return { id, kind: 'long', raw: '' };
  const t = line.trim();
  if (t === '') return { id, kind: 'blank', raw: '' };
  if (t.startsWith('#')) return { id, kind: 'comment', raw: t };
  // 目的地の行。形が違っても行として出して打ち直させる（, が 3 つ以上なら残りは経度の欄に入れて間違いにする）
  const c1 = t.indexOf(',');
  if (c1 < 0) return { id, kind: 'entry', name: t, lat: '', lon: '' };
  const c2 = t.indexOf(',', c1 + 1);
  if (c2 < 0) return { id, kind: 'entry', name: t.slice(0, c1).trim(), lat: t.slice(c1 + 1).trim(), lon: '' };
  return { id, kind: 'entry', name: t.slice(0, c1).trim(), lat: t.slice(c1 + 1, c2).trim(), lon: t.slice(c2 + 1).trim() };
}
function destLineOfRow(r) {
  if (r.kind === 'entry') return `${String(r.name).trim()},${String(r.lat).trim()},${String(r.lon).trim()}`;
  if (r.kind === 'comment') return r.raw;
  if (r.kind === 'blank') return '';
  return null;   // long は書けない（消すまで保存させない）
}
// 書く行（下書きから）
function destBuildLines() {
  const lines = destState.rows.map(destLineOfRow).filter(l => l !== null);
  // 終わりの空行は落とす（ファイルの最後の改行は本体が付ける）
  while (lines.length > 0 && lines[lines.length - 1] === '') lines.pop();
  return lines;
}
function destUtf8Len(s) { return new TextEncoder().encode(s).length; }

// ---- 本体からの行（handleSettingsSerialLine から）----
function destOnGetStart() { destState.rx = destNewRx(); }
// 目的地の行なら true（settings_editor.js に「扱った」と返す）
function destHandleGetLine(line) {
  const rx = destState.rx;
  const body = (head) => line.substring(head.length);
  if (line.startsWith('PONS:DEST_FLASH,')) {
    const f = body('PONS:DEST_FLASH,').split(',');
    rx.flash.push({ name: f[0], lat: Number(f[1]), lon: Number(f[2]) });
  } else if (line.startsWith('PONS:DESTCSV_INFO,')) {
    const f = body('PONS:DESTCSV_INFO,').split(',').map(Number);
    rx.info = { sd: f[0], maxEntries: f[1], lineMax: f[2], nameMax: f[3] };
  } else if (line.startsWith('PONS:DESTCSV_LINE,')) {
    rx.lines.push(body('PONS:DESTCSV_LINE,'));
  } else if (line.startsWith('PONS:DESTCSV_LONG,')) {
    rx.lines.push(null);
  } else if (line.startsWith('PONS:DESTCSV_END,')) {
    rx.end = true;
    rx.truncated = body('PONS:DESTCSV_END,').split(',')[1] === '1';
  } else {
    return false;
  }
  return true;
}
// PONS:SETTINGS_END を受けたとき
function destOnSettingsEnd() {
  const rx = destState.rx;
  destState.rx = destNewRx();
  destState.sd = rx.info ? rx.info.sd : null;
  if (rx.info) Object.assign(destState, { maxEntries: rx.info.maxEntries, lineMax: rx.info.lineMax, nameMax: rx.info.nameMax });
  destState.complete = rx.end && !rx.truncated;
  destState.flash = rx.flash;
  destState.origLines = rx.lines.slice();
  destState.rows = rx.lines.map(destRowFromLine);
}

// ---- 下書きの比べ・確かめ ----
function destEditable() {
  return (destState.sd === 0 || destState.sd === 1) && destState.complete;
}
function destHasChanges() {
  if (!destEditable()) return false;
  // 長すぎる行（送り直せない）は比べる行に入れず、消したら「変わる」。触らなければ、ほかの設定の保存を邪魔しない
  const longNow = destState.rows.filter(r => r.kind === 'long').length;
  if (longNow !== destState.origLines.filter(l => l === null).length) return true;
  // 受けた行を下書きと同じ形（前後・カンマの前後の空白を落とす）にして比べる。空白だけの違いでは書き直さない
  const orig = destState.origLines.filter(l => l !== null).map(l => destLineOfRow(destRowFromLine(l)));
  while (orig.length > 0 && orig[orig.length - 1] === '') orig.pop();
  const now = destBuildLines();
  return now.length !== orig.length || now.some((l, i) => l !== orig[i]);
}
function destEntryRows() { return destState.rows.filter(r => r.kind === 'entry'); }

// 行ごとの間違い { id: 文 }。本体（mysd.cpp の serial_apply_destcsv）と同じ基準
function destRowErrors() {
  const errs = {};
  const seen = new Map();   // 小文字の名前 → 'FLASH' | 行の番号
  for (const f of destState.flash) seen.set(String(f.name).toLowerCase(), `内蔵の ${f.name}`);
  let entries = 0;
  destState.rows.forEach((r, i) => {
    if (r.kind === 'long') { errs[r.id] = `${destState.lineMax} バイトを超える行は本体から全部読めません。消して、打ち直してください。`; return; }
    if (r.kind === 'comment') {
      if (destUtf8Len(r.raw) > destState.lineMax) errs[r.id] = `注記が ${destState.lineMax} バイトを超えています。`;
      else if (/[\x00-\x08\x0a-\x1f\x7f]/.test(r.raw)) errs[r.id] = '注記に制御文字があります。';
      return;
    }
    if (r.kind !== 'entry') return;
    entries++;
    const name = String(r.name).trim(), latT = String(r.lat).trim(), lonT = String(r.lon).trim();
    const num = /^-?(\d+\.?\d*|\.\d+)$/;
    let e = '';
    if (name === '') e = '名前を入れてください。';
    else if (!/^[\x20-\x7e]+$/.test(name)) e = '名前は半角の英数字と記号だけです（本体の画面に日本語は出ません）。';
    else if (name.includes(',')) e = '名前に , は使えません。';
    else if (name.startsWith('#')) e = '名前を # で始めると注記になります。';
    else if (name.length > destState.nameMax) e = `名前は ${destState.nameMax} 字までです。`;
    else if (!num.test(latT) || !num.test(lonT) || latT.length >= 32 || lonT.length >= 32) e = '緯度・経度は 10 進の数で入れてください（例: 34.637688）。';
    else {
      const lat = Number(latT), lon = Number(lonT);
      if (!(lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180)) e = '緯度は −90〜90、経度は −180〜180 です。';
      else if (lat === 0 && lon === 0) e = '0,0 は使えません。';
    }
    if (!e && destUtf8Len(destLineOfRow(r)) > destState.lineMax) e = `1 行が ${destState.lineMax} バイトを超えます（座標の桁を減らしてください）。`;
    if (!e) {
      const k = name.toLowerCase();
      if (seen.has(k)) e = `${seen.get(k)}と同じ名前です（本体は起動時にこの行を足しません）。`;
      else seen.set(k, `ファイルの ${i + 1} 行目の ${name} `);
    }
    if (!e && entries > destState.maxEntries) e = `目的地は ${destState.maxEntries} 件までです（内蔵と合わせて 100 件）。`;
    if (e) errs[r.id] = e;
  });
  return errs;
}
// settings_editor.js の validateAllDrafts() から。間違いがあれば保存させない
function destErrors() {
  if (!destHasChanges()) return {};
  const n = Object.keys(destRowErrors()).length;
  return n > 0 ? { destcsv: `目的地の一覧に直すところが ${n} 行あります。` } : {};
}
// 起動したときの目的地の名前（内蔵＋下書きの SD の行で、足されるもの）
function destNamesAfterBoot() {
  const names = destState.flash.map(f => f.name);
  const errs = destRowErrors();
  for (const r of destEntryRows()) if (!errs[r.id]) names.push(String(r.name).trim());
  return names;
}
// 保存の前に知らせること
function destWarnings() {
  const w = [];
  if (!destHasChanges()) return w;
  const errs = destRowErrors();
  for (const r of destEntryRows()) {
    if (errs[r.id]) continue;
    const lat = Number(r.lat), lon = Number(r.lon), b = DEST_JAPAN_BOX;
    if (lat < b.latMin || lat > b.latMax || lon < b.lonMin || lon > b.lonMax)
      w.push(`【要確認】目的地 ${String(r.name).trim()}（${String(r.lat).trim()},${String(r.lon).trim()}）が日本の外です。緯度と経度の入れ違い・桁の間違いでないか確かめてください。`);
  }
  // settings.txt の destination（次の起動で選ぶ目的地）が一覧から消える
  const sel = String(settingsState.draft.destination ?? '').trim();
  if (sel && !destNamesAfterBoot().includes(sel))
    w.push(`次の起動で選ぶ目的地「${sel}」が一覧から無くなります。本体は PLATHOME を選びます（「ナビ・地図」の目的地を選び直してください）。`);
  w.push('目的地の一覧は保存しても本体の次の起動まで使われません。保存したら本体を再起動してください。機体・予備機・ボートの 3 台で同じにしないと、無線で目的地が合いません（受信機に無い目的地は「未選択」になります）。');
  return w;
}
// 差分の画面に出す 1 行（settings_editor.js の computeSettingsDiffs() から）
function destDiff() {
  if (!destHasChanges()) return null;
  const before = destState.origLines.filter(l => l !== null).map(destRowFromLine).filter(r => r.kind === 'entry');
  const after = destEntryRows();
  const key = (r) => String(r.name).trim();
  const bmap = new Map(before.map(r => [key(r), r]));
  const amap = new Map(after.map(r => [key(r), r]));
  const added = after.filter(r => !bmap.has(key(r))).map(key);
  const removed = before.filter(r => !amap.has(key(r))).map(key);
  const moved = after.filter(r => {
    const b = bmap.get(key(r));
    return b && (String(b.lat).trim() !== String(r.lat).trim() || String(b.lon).trim() !== String(r.lon).trim());
  }).map(key);
  const parts = [];
  if (added.length) parts.push(`足す: ${added.join(', ')}`);
  if (removed.length) parts.push(`消す: ${removed.join(', ')}`);
  if (moved.length) parts.push(`座標を変える: ${moved.join(', ')}`);
  if (!parts.length) parts.push('並び・注記だけ');
  const oldVal = destState.sd === 1 ? `${before.length} 件` : 'ファイル無し';
  return { schema: DEST_SCHEMA, oldVal, newVal: `${after.length} 件（${parts.join(' / ')}）`, wasMissing: destState.sd !== 1 };
}

// ---- 画面 ----
function destPanelHtml() {
  let h = '<div id="dest-panel" style="border:1px solid #cbd5e1; border-radius:8px; padding:12px 14px; background:#fff; margin-top:8px;">';
  h += '<div style="display:flex; align-items:center; gap:8px; flex-wrap:wrap; margin-bottom:6px;">' +
       '<span style="font-weight:bold; font-size:0.95rem;">📍 目的地の一覧（SD の destinations.csv）</span>';
  if (destState.sd === null) {   // 目的地の一覧の行が届かなかった＝1.19 の本体
    return h + '</div><div style="color:#64748b; font-size:0.85rem;">この本体では目的地の一覧を編集できません（ファーム 1.20 から）。</div></div>';
  }
  if (!destEditable()) {
    const why = destState.sd === -1 ? 'SD カードが読めないので、destinations.csv を見られません。'
      : 'destinations.csv を全部受け取れませんでした（400 行を超えるか、通信が途中で切れた）。本体設定を読み直すか、SD を PC で直してください。';
    return h + `</div><div style="color:#b91c1c; font-size:0.85rem;">${why}</div></div>`;
  }
  const changed = destHasChanges();
  const errs = destRowErrors();
  const nEntries = destEntryRows().length;
  h += `<span class="sbadge ${destState.sd === 1 ? 'sbadge-reboot' : 'sbadge-missing'}">${destState.sd === 1 ? 'ファイルあり' : 'ファイル無し'}</span>` +
       `<span style="font-size:0.8rem; color:#475569;">SD の目的地 <b id="dest-count">${nEntries}</b> / ${destState.maxEntries} 件</span>` +
       `<span id="dest-changed-badge" class="sbadge sbadge-changed" style="${changed ? '' : 'display:none;'}">変更あり</span>` +
       '</div>';
  h += '<div class="setting-desc" style="margin-bottom:6px;">内蔵（FLASH）の目的地は変えられません。SD の行はその後ろに並び、本体の目的地の選択もこの順です。足した目的地は、保存して本体を再起動してから選べます。' +
       '内蔵や上の行と同じ名前（大文字・小文字は区別しない）の行は、本体が起動時に足しません。注記（# の行）と空行はそのまま残します。</div>';
  h += `<div class="setting-caution" style="margin-bottom:8px;">⚠️ ${escHtml(DEST_SCHEMA.caution)}</div>`;
  h += '<table style="width:100%; border-collapse:collapse; font-size:0.84rem;">' +
       '<thead><tr style="background:#f1f5f9; text-align:left;"><th style="padding:4px 6px; width:2.5em;">#</th><th style="padding:4px 6px;">名前</th>' +
       '<th style="padding:4px 6px;">緯度</th><th style="padding:4px 6px;">経度</th><th style="padding:4px 6px;"></th><th style="padding:4px 6px; width:9em;"></th></tr></thead><tbody>';
  let no = 0;
  for (const f of destState.flash) {
    no++;
    h += `<tr style="background:#f8fafc; color:#475569;"><td style="padding:3px 6px;">${no}</td><td style="padding:3px 6px;"><b>${escHtml(f.name)}</b> <span class="sbadge sbadge-normal">FLASH</span></td>` +
         `<td style="padding:3px 6px; font-family:var(--font-mono);">${f.lat.toFixed(6)}</td><td style="padding:3px 6px; font-family:var(--font-mono);">${f.lon.toFixed(6)}</td>` +
         `<td style="padding:3px 6px;"><a href="https://www.google.com/maps?q=${f.lat.toFixed(6)},${f.lon.toFixed(6)}" target="_blank" rel="noopener">地図</a></td><td></td></tr>`;
  }
  const shown = destState.rows.filter(r => r.kind !== 'blank');
  destState.rows.forEach((r) => {
    const err = errs[r.id] || '';
    const bg = err ? '#fef2f2' : '';
    const k = shown.indexOf(r);
    const ops = `<button onclick="destMoveRow(${r.id},-1)" title="上へ" ${k === 0 ? 'disabled' : ''}>↑</button>` +
                `<button onclick="destMoveRow(${r.id},1)" title="下へ" ${k === shown.length - 1 ? 'disabled' : ''}>↓</button>` +
                `<button onclick="destDeleteRow(${r.id})" title="この行を消す">🗑</button>`;
    if (r.kind === 'blank') return;   // 空行は出さない（位置は残す）
    if (r.kind === 'entry') no++;
    if (r.kind === 'comment' || r.kind === 'long') {
      h += `<tr id="dest-row-${r.id}" style="background:${bg || '#fafafa'}; color:#64748b;"><td style="padding:3px 6px;"></td>` +
           `<td colspan="4" style="padding:3px 6px; font-family:var(--font-mono);">${r.kind === 'long' ? '（長すぎる行）' : escHtml(r.raw)}` +
           `<div id="dest-err-${r.id}" class="setting-err-msg" style="${err ? '' : 'display:none;'}">${err ? '❌ ' + escHtml(err) : ''}</div></td>` +
           `<td style="padding:3px 6px; white-space:nowrap;">${ops}</td></tr>`;
      return;
    }
    const ll = { lat: Number(r.lat), lon: Number(r.lon) };
    const mapOk = Number.isFinite(ll.lat) && Number.isFinite(ll.lon) && String(r.lat).trim() !== '' && String(r.lon).trim() !== '';
    h += `<tr id="dest-row-${r.id}" style="background:${bg};"><td style="padding:3px 6px;">${no}</td>` +
         `<td style="padding:3px 6px;"><input type="text" value="${escHtml(r.name)}" maxlength="${destState.nameMax + 4}" style="width:11em;" oninput="destOnInput(${r.id},'name',this.value)"></td>` +
         `<td style="padding:3px 6px;"><input type="text" value="${escHtml(r.lat)}" style="width:10em; font-family:var(--font-mono);" oninput="destOnInput(${r.id},'lat',this.value)"></td>` +
         `<td style="padding:3px 6px;"><input type="text" value="${escHtml(r.lon)}" style="width:10em; font-family:var(--font-mono);" oninput="destOnInput(${r.id},'lon',this.value)"></td>` +
         `<td style="padding:3px 6px;"><span id="dest-map-${r.id}">${mapOk ? `<a href="https://www.google.com/maps?q=${ll.lat},${ll.lon}" target="_blank" rel="noopener">地図</a>` : ''}</span></td>` +
         `<td style="padding:3px 6px; white-space:nowrap;">${ops}</td></tr>` +
         `<tr id="dest-errrow-${r.id}" style="${err ? '' : 'display:none;'}"><td></td><td colspan="5" style="padding:0 6px 4px;">` +
         `<div id="dest-err-${r.id}" class="setting-err-msg">${err ? '❌ ' + escHtml(err) : ''}</div></td></tr>`;
  });
  h += '</tbody></table>';
  h += '<div style="display:flex; gap:6px; flex-wrap:wrap; margin-top:8px; align-items:center;">' +
       '<button onclick="destAddRow()">＋ 目的地を足す</button>' +
       '<button onclick="destAddRow(true)" title="# で始まる注記の行（本体は読み飛ばす）">＋ 注記を足す</button>' +
       `<button onclick="destRevert()" ${changed ? '' : 'disabled style="opacity:0.5;"'}>✖ 目的地の変更を破棄</button>` +
       '<button onclick="destExportCsv()" title="いまの下書きを destinations.csv として PC に保存します">💾 CSV を PC に保存</button>' +
       '<input type="file" id="dest-import-input" accept=".csv,.txt" style="display:none;" onchange="destImportCsv(this)">' +
       '<button onclick="document.getElementById(\'dest-import-input\').click()" title="PC の destinations.csv を読み込んで下書きにします（まだ本体には書きません）">📂 CSV を読み込む</button>' +
       '</div></div>';
  return h;
}

// 1 か所を直したら、行の間違いの表示と、画面の下の数・ボタンだけを出し直す（入力中の欄の focus を保つ）
function destRefreshVisuals() {
  const errs = destRowErrors();
  for (const r of destState.rows) {
    const el = document.getElementById(`dest-err-${r.id}`);
    if (!el) continue;
    const e = errs[r.id] || '';
    el.textContent = e ? `❌ ${e}` : '';
    const row = document.getElementById(`dest-row-${r.id}`);
    const errRow = document.getElementById(`dest-errrow-${r.id}`);
    if (errRow) errRow.style.display = e ? '' : 'none';
    else el.style.display = e ? '' : 'none';
    if (row && r.kind === 'entry') row.style.background = e ? '#fef2f2' : '';
    const m = document.getElementById(`dest-map-${r.id}`);
    if (m && r.kind === 'entry') {
      const lat = Number(r.lat), lon = Number(r.lon);
      const ok = Number.isFinite(lat) && Number.isFinite(lon) && String(r.lat).trim() !== '' && String(r.lon).trim() !== '';
      m.innerHTML = ok ? `<a href="https://www.google.com/maps?q=${lat},${lon}" target="_blank" rel="noopener">地図</a>` : '';
    }
  }
  const cnt = document.getElementById('dest-count');
  if (cnt) cnt.textContent = String(destEntryRows().length);
  const b = document.getElementById('dest-changed-badge');
  if (b) b.style.display = destHasChanges() ? '' : 'none';
  renderSettingsCats();
  updateSettingsFooter();
}
function destOnInput(id, field, val) {
  const r = destState.rows.find(x => x.id === id);
  if (!r || r.kind !== 'entry') return;
  r[field] = val;
  destRefreshVisuals();
}
function destRerender() { renderSettingsAll(); }
// 注記の文を、本体が 1 行で受けられる長さ（UTF-8 で lineMax バイト）の注記の行に折り返す
function destCommentRows(text) {
  const rows = [];
  // 文字（コードポイント）で切る（絵文字を途中で切ると、本体から返る行と合わなくなる）
  let rest = Array.from(String(text).replace(/[\x00-\x08\x0a-\x1f\x7f]/g, ' ').trim());
  do {
    let n = rest.length;
    while (n > 1 && destUtf8Len(`# ${rest.slice(0, n).join('')}`) > destState.lineMax) n--;
    rows.push({ id: destState.nextId++, kind: 'comment', raw: `# ${rest.slice(0, n).join('')}`.trim() });
    rest = Array.from(rest.slice(n).join('').trim());
  } while (rest.length > 0);
  return rows;
}
function destAddRow(comment = false) {
  if (!destEditable()) return;
  if (comment) {
    const t = prompt('注記（# のあとに書く。本体は読み飛ばします）:', '');
    if (t === null) return;
    destState.rows.push(...destCommentRows(t));
  } else {
    // 終わりの空行より前に入れる（終わりの空行は書くときに落ちるが、間に挟まると空行が残る）
    let at = destState.rows.length;
    while (at > 0 && destState.rows[at - 1].kind === 'blank') at--;
    destState.rows.splice(at, 0, { id: destState.nextId++, kind: 'entry', name: '', lat: '', lon: '' });
  }
  destRerender();
}
function destDeleteRow(id) {
  const i = destState.rows.findIndex(x => x.id === id);
  if (i < 0) return;
  const r = destState.rows[i];
  if (r.kind === 'entry' && String(r.name).trim() !== '' && !confirm(`目的地 ${String(r.name).trim()} を一覧から消しますか？（保存するまで本体には書きません）`)) return;
  destState.rows.splice(i, 1);
  destRerender();
}
// 画面に出している行（空行は出さない）の 1 つ上・下と入れ替える
function destMoveRow(id, dir) {
  const rows = destState.rows;
  const i = rows.findIndex(x => x.id === id);
  if (i < 0) return;
  let j = i + dir;
  while (j >= 0 && j < rows.length && rows[j].kind === 'blank') j += dir;
  if (j < 0 || j >= rows.length) return;
  [rows[i], rows[j]] = [rows[j], rows[i]];
  destRerender();
}
function destRevert() {
  destState.rows = destState.origLines.map(destRowFromLine);
  destRerender();
}
// 保存の前の中身（直前の保存前に戻す用）
function destSnapshot() { return destState.origLines.slice(); }
function destRestoreSnapshot(lines) {
  if (!lines || !destEditable()) return;
  destState.rows = lines.map(destRowFromLine);
}
function destExportCsv() {
  const lines = destBuildLines();
  const blob = new Blob([lines.map(l => l + '\n').join('')], { type: 'text/csv;charset=utf-8' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = 'destinations.csv';
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}
function destImportCsv(input) {
  const file = input.files && input.files[0];
  input.value = '';
  if (!file || !destEditable()) return;
  const reader = new FileReader();
  reader.onload = () => {
    const text = String(reader.result || '').replace(/^\uFEFF/, '');
    const lines = text.split(/\r?\n/);
    if (lines.length > 0 && lines[lines.length - 1] === '') lines.pop();
    // 長い注記は折り返す（1 行の上限は本体が受けられる長さ）
    const rows = [];
    for (const l of lines) {
      const r = destRowFromLine(l);
      if (r.kind === 'comment' && destUtf8Len(r.raw) > destState.lineMax) rows.push(...destCommentRows(r.raw.replace(/^#\s?/, '')));
      else rows.push(r);
    }
    destState.rows = rows;
    destRerender();
    alert(`${file.name} から ${destEntryRows().length} 件の目的地を下書きに読み込みました。\nまだ本体には保存されていません。「📋 変更内容を確認して保存...」で保存してください。`);
  };
  reader.readAsText(file);
}

// ---- 保存（settings_editor.js の commitSettingsToPons() から。SAVE の直前に、どちらか一方を必ず呼ぶ）----
// 中身を送って本体に受けておかせる。失敗したら Error を投げる（本体は断った時点で受けた分を捨てている）
async function destSendStaged(prog) {
  const lines = destBuildLines();
  const entries = lines.filter(l => l !== '' && !l.startsWith('#')).length;
  prog.textContent = '目的地の一覧（destinations.csv）を送信中...';
  const rb = await sendSettingCmdAndWait('PONS:SETTINGS_SET,destcsv.begin:');
  if (!rb.startsWith('PONS:SETTINGS_OK,destcsv.begin')) throw new Error(`目的地の一覧の送信を始められませんでした (${rb})`);
  for (let i = 0; i < lines.length; i++) {
    prog.textContent = `目的地の一覧を送信中 (${i + 1} / ${lines.length}) ...`;
    const rep = await sendSettingCmdAndWait(`PONS:SETTINGS_SET,destcsv.line:${lines[i]}`);
    // 本体は受けた行をそのまま返す。行は前後の空白が落ちて届く（serial.js）ので、比べるときもそろえる
    const want = `PONS:SETTINGS_OK,destcsv.line,${i + 1},${lines[i]}`.trim();
    if (rep !== want) {
      const why = rep.startsWith('PONS:SETTINGS_ERR,SAME_NAME') ? '（内蔵か上の行と同じ名前）'
                : rep.startsWith('PONS:SETTINGS_ERR,FULL') ? '（多すぎる）'
                : rep.startsWith('PONS:SETTINGS_ERR,BAD_VALUE') ? '（形が違う）' : '';
      throw new Error(`目的地の一覧の ${i + 1} 行目「${lines[i]}」を本体が受け付けませんでした${why} (${rep})`);
    }
  }
  const crc = computeCrc32(lines.map(l => l + '\n').join(''));
  const re = await sendSettingCmdAndWait(`PONS:SETTINGS_SET,destcsv.end:${lines.length},${entries},${crc}`);
  if (!re.startsWith(`PONS:SETTINGS_OK,destcsv.end,${lines.length},${entries},`)) throw new Error(`目的地の一覧が本体で食い違いました (${re})`);
}
// 目的地を変えずに保存するとき。前の保存の失敗で本体に残った中身を捨てさせる（SAVE で書かれないように）
async function destSendDiscard() {
  const r = await sendSettingCmdAndWait('PONS:SETTINGS_SET,destcsv.discard:');
  if (r.startsWith('PONS:SETTINGS_ERR,UNKNOWN_KEY')) return;   // 1.19 の本体（目的地の一覧の編集が無い。捨てるものも無い）
  if (!r.startsWith('PONS:SETTINGS_OK,destcsv.discard')) throw new Error(`本体の目的地の決めかけを捨てられませんでした (${r})`);
}
