// ============================================================
// File    : tools/repons/live_demo.js
// Project : PONS v7.1 / v7.2 Re:PONS
// Role    : ライブ配信の窓（live.html）の「🎬 デモ」。作り物の飛行を、受信機が USB へ流すのと同じ行
//           （PONS:LIVE / LT / LN / LS）にして返す。live.js は記録の再生と同じ道でこの行を読む（描く側はデモを知らない）。
//           飛行: 琵琶湖のプラットホームの台の上（YAW ALIGN）→ 離陸（GROUND → WAIT → IAS*）→ 北パイロンの方へ
//           Auto10km の往路（途中で受信が 7 秒途切れる・よそ見でコース警告）→ 10.475 km で折り返し → 復路で着水（約 48 分）。
// Author  : MasaoC (@masao_mobile)
// Updated : 2026-11-29
// ============================================================
//
// ★ 本物のログは使わない（2026-11-29 ユーザー。大会ログは公開の許可が無い）。速さ・高さ・揺れ・風の大きさの目安だけ
//   2026 年大会の飛行に合わせた（対地 約 6 m/s・IAS* 約 7 m/s・ロールの揺れ 約 1.3°・V/S の揺れ 約 0.2 m/s・風 約 2 m/s・衛星 28〜30）。
//   位置・時刻・経路は作り物。乱数の種は固定（毎回同じ飛行）で、時刻だけ押したときの時計に合わせる。
// ★ 受信機の判断（Auto10km の折り返し・コースのずれ・旋回角速度・方位変化の警告・コース警告・IAS* の地上と飛行中・
//   MaxGS・取りこぼしの数え方・受信強度の本数）は本体の式をなぞって作る（.ino の nav 部分・sound.cpp の update_tone・
//   tas.cpp の tas_tick・gnss.cpp の update_maxgs・link.cpp）。**デモの行を作るための写し**で、ライブの描き方には効かない。
//   本体が変わってここがずれても、デモの動きが少し違うだけなので、写しの指紋（run_live_tests.py）には入れていない。
// ★ 地点（src/navdata.h）・内蔵の地図（src/navdata.cpp の琵琶湖の 3 島）・SD の雛形の地図（sd/mapdata.csv）・
//   本体の定数（D の名前は settings.h の #define と同じ）は、run_live_tests.py が本体と照合する。
// ★ 行の形は docs/pons_webserial_protocol.md §4 (9)、LinkTelem の並びは live.js の decodeLT（encodeLT はその逆）。
(function (global) {
  'use strict';

  // ---- 本体と同じ地点（src/navdata.h。公式ルール 2026.06.21）----
  const SITE = {
    PLA_LAT: 35.294222, PLA_LON: 136.254333,
    PILON_NORTH_LAT: 35.377878, PILON_NORTH_LON: 136.189907,
    PILON_SOUTH_LAT: 35.274220, PILON_SOUTH_LON: 136.136183,
    PILON_1KM_LAT: 35.297961, PILON_1KM_LON: 136.243624,
    TAKESHIMA_LAT: 35.296584352454964, TAKESHIMA_LON: 136.1780537684742,
    // TF の場所
    KASAOKA03_LAT: 34.47279970618015, KASAOKA03_LON: 133.48709625574276,
    KASAOKA21_LAT: 34.478052347552534, KASAOKA21_LON: 133.49019541873756,
    SHIRAHAMA34_LAT: 33.65990086582646, SHIRAHAMA34_LON: 135.3583428994715,
    SHIRAHAMA16_LAT: 33.67084744715886, SHIRAHAMA16_LON: 135.35281842373365,
  };
  // 内蔵の目的地（src/navdata.cpp の init_destinations()。並びも同じ）
  const DESTS = [
    ['PLATHOME', SITE.PLA_LAT, SITE.PLA_LON], ['N_PILON', SITE.PILON_NORTH_LAT, SITE.PILON_NORTH_LON],
    ['S_PILON', SITE.PILON_SOUTH_LAT, SITE.PILON_SOUTH_LON], ['TAKESHIMA', SITE.TAKESHIMA_LAT, SITE.TAKESHIMA_LON],
    ['KASAOKA03', SITE.KASAOKA03_LAT, SITE.KASAOKA03_LON], ['KASAOKA21', SITE.KASAOKA21_LAT, SITE.KASAOKA21_LON],
    ['SHIRAHAMA34', SITE.SHIRAHAMA34_LAT, SITE.SHIRAHAMA34_LON], ['SHIRAHAMA16', SITE.SHIRAHAMA16_LAT, SITE.SHIRAHAMA16_LON],
  ];
  // 内蔵の地図（src/navdata.cpp の flashmaps[] の先頭 3 つ＝琵琶湖の島。[経度, 緯度] の順で本体と同じ）。
  // 4 つめから（阪大・笠岡・白浜・烏）は琵琶湖から 1° 以上離れていて画面に出ないので流さない
  const FLASHMAPS = [
    ['g_Okishima', [136.0769088607755, 35.21038374683805, 136.0708233623226, 35.21241872134723, 136.0623026873304, 35.20950590839073,
      136.0535721871087, 35.21055415403649, 136.0552235797892, 35.2038605237371, 136.0505054301688, 35.19897385483104,
      136.0579600332858, 35.19990514421023, 136.0633659977478, 35.20558123298269, 136.0679873597187, 35.20313886524324,
      136.0769088607755, 35.21038374683805]],
    ['g_Takeshima', [136.1791589861376, 35.29716068038715, 136.1777344333285, 35.29669382781091, 136.1772921019273, 35.29600789212441,
      136.1782442605164, 35.29614077343304, 136.1791589861376, 35.29716068038715]],
    ['g_Chikubushima', [136.1408267964406, 35.41939915652542, 136.1439237744329, 35.41973966541397, 136.1458430188931, 35.42190963520056,
      136.1454323899703, 35.42511206237064, 136.1438652329591, 35.42333719768954, 136.1426500169115, 35.4243034801035,
      136.1417556191338, 35.42223281537326, 136.140243732289, 35.42034015096833, 136.1408267964406, 35.41939915652542]],
  ];
  // SD の雛形の地図（sd/mapdata.csv。[経度, 緯度] の順）
  const SDMAPS = [
    ['g_Koganroad', [136.2455328999009, 35.28386007051213, 136.2468614675958, 35.28391961411462, 136.2495933578609, 35.28631941173479,
      136.2530553938902, 35.28969870461576, 136.2557860962248, 35.29270667000694, 136.2572233113205, 35.2947246932563]],
  ];

  // ---- 本体の定数（名前は settings.h と同じ。run_live_tests.py が照合する）----
  const D = {
    NAV_MIN_GS_MPS: 2.0, TAS_AIR_GS_MPS: 2.0, TAS_GND_GS_MPS: 1.0, TAS_SWITCH_HOLD_MS: 10000, TAS_LAND_HOLD_MS: 5000,
    ESKF_YAW_ALIGN_ACC95_DEG: 179.5, ESKF_YAW_TRUST_95_DEG: 10.0, ESKF_YAW_DRIFT_95_DEG: 10.0, ESKF_YAW_TRUST_HYST_DEG: 3.0,
    VARIO_DEADBAND_KF_MPS: 0.20, AIRSPEED_V0_MPS: 7.07, AIRSPEED_CURVE_K_DEG: 10.0, AIRSPEED_MIN_MPS: 5.8, AIRSPEED_MAX_MPS: 9.9,
    BAT_FULL_VOLTAGE: 4.15, BAT_ZERO_VOLTAGE: 3.4,
  };
  // 本体の中に数字で書いてある値（.ino・link.cpp。#define ではないので照合しない）
  const auto10kTurnKm = 10.475, auto10kBackKm = 1.5;   // .ino の Auto10km（公式 10.975 km − 500 m / 1 km + 500 m）
  const numSamples = 4;                                 // .ino の NUM_SAMPLES（旋回角速度の窓）
  const nosignalMs = 10000;                             // link.cpp の NOSIGNAL_MS（ローワー）
  const rssiFloorSf8 = -113;                            // link.cpp の SF8 の限界（3 本 > −83 / 2 本 > −93 / 1 本 > −103）

  const LINK_PROTO_VER = 10, LINKTELEM_SIZE = 69;
  const RH = { GS: 0x0001, TTRACK: 0x0002, GNSSALT: 0x0004, KFALT: 0x0008, KFVS: 0x0010, PRESS: 0x0020, DATE: 0x0040, NUMSAT: 0x0080,
    ATT: 0x0200, ATT_YAW: 0x0400, ATT_AVG: 0x0800, ATT_TRIM: 0x1000, ATT_WIND: 0x2000, TAS: 0x4000, ALPHA: 0x8000 };
  const LSF = { ESKF_EN: 0x0001, YAW_REL: 0x0002, YAW_HC: 0x0004, TRACKWARN: 0x0080, CWARN: 0x0100, VSI: 0x0200, VARIO_OK: 0x0400,
    NAV_VALID: 0x2000, WIND: 0x4000, LEAVING: 0x8000 };
  const LINK_TAS_CLAMPED = 0x01, LINK_TAS_HDR = 0x02;
  const HDR_TT = 0, HDR_TAS = 2, HDR_TAS_CLAMP = 3, HDR_TAS_GROUND = 4;
  const HSTRIKE_NONE = 0, HSTRIKE_GROUND = 1, HSTRIKE_YAW_ALIGN = 2;
  const EGS_OK = 0, EGS_YAW_ALIGN = 2;
  const DMODE_AUTO10K = 2, AUTO10K_AWAY = 0, AUTO10K_INTO = 1;
  // 回転枠（link_wire2.h の W2S_*）
  const SLOT = { DATE: 0, WIND: 1, TRIM: 2, HACC: 3, ALTV: 4, WIND2: 5, PRESS: 6, NAV: 7 };

  // ---- 筋書き [s]（デモを始めた時刻が 0）----
  const T_TO = 100;              // 台の上にいる時間（離陸まで）
  const RUNWAY_HDG = 292;        // 台の向き
  const STALE_TRK = 301;         // 台へ運び上げたときの GNSS の真方位（止まっている間は最後の値のまま）
  const OUT_HDG = 326;           // 往路でパイロットが向けたい方位（プラットホームから北パイロンは 328°）
  const DROP_AT = T_TO + 390, DROP_S = 7.5;   // 受信の途切れ（ボートが向きを変えてアンテナが陰になった）
  const DISTRACT_AT = T_TO + 640;              // よそ見で右へ 16° ずれる。コース警告を聞いて戻す
  const FATIGUE_AFTER_FLIP = 840;              // 折り返してから脚が売り切れ始めるまで
  const WATER_ALT = 85.0, H_PLAT = 9.6;        // 湖面の KF 高度 [m]・台の高さ [m]

  const SCENES = [
    { key: 'start', label: '台の上から' },
    { key: 'takeoff', label: '離陸の直前から' },
    { key: 'cruise', label: '巡航中から' },
    { key: 'warn', label: 'コース警告の手前から' },
    { key: 'turn', label: '折り返しの手前から' },
    { key: 'splash', label: '着水の手前から' },
  ];

  // ---- 道具 ----
  const RAD = Math.PI / 180;
  const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
  const norm360 = (a) => ((a % 360) + 360) % 360;
  const norm180 = (a) => { const x = norm360(a); return x > 180 ? x - 360 : x; };
  const smooth = (x) => { const u = clamp(x, 0, 1); return u * u * (3 - 2 * u); };
  function makeRng(seed) {
    let a = seed >>> 0, spare = null;
    const u = () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
    const n = () => {
      if (spare !== null) { const s = spare; spare = null; return s; }
      let x, y, r;
      do { x = u() * 2 - 1; y = u() * 2 - 1; r = x * x + y * y; } while (r >= 1 || r === 0);
      const f = Math.sqrt(-2 * Math.log(r) / r);
      spare = y * f;
      return x * f;
    };
    return { u, n };
  }
  // ゆっくり揺れる量（Ornstein-Uhlenbeck）。sd は落ち着いたときの標準偏差、tau は相関時間 [s]
  function ou(R, sd, tau) {
    return { x: 0, step(dt) { const a = Math.exp(-dt / tau); this.x = this.x * a + sd * Math.sqrt(1 - a * a) * R.n(); return this.x; } };
  }
  // 本体の calculateDistanceKm / calculateTrueCourseRad と同じ（大円・半径 6371 km）
  function distKm(la1, lo1, la2, lo2) {
    const p1 = la1 * RAD, p2 = la2 * RAD, dp = p2 - p1, dl = (lo2 - lo1) * RAD;
    const h = Math.sin(dp / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
    return 6371.0 * 2 * Math.atan2(Math.sqrt(h), Math.sqrt(1 - h));
  }
  function bearing(la1, lo1, la2, lo2) {
    const p1 = la1 * RAD, p2 = la2 * RAD, dl = (lo2 - lo1) * RAD;
    return norm360(Math.atan2(Math.sin(dl) * Math.cos(p2), Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl)) / RAD);
  }
  // プラットホームを原点にした東・北 [m] ⇔ 緯度経度（20 km の中なら十分）
  const M_LAT = 111320.0, M_LON = 111320.0 * Math.cos(SITE.PLA_LAT * RAD);
  const toLat = (n) => SITE.PLA_LAT + n / M_LAT;
  const toLon = (e) => SITE.PLA_LON + e / M_LON;
  const atan2deg = (e, n) => norm360(Math.atan2(e, n) / RAD);
  const tasFromAlpha = (a) => {   // attitude.cpp の airspeed_from_pitch（設計重量）
    const d = D.AIRSPEED_CURVE_K_DEG + a;
    if (d <= 0.01) return { v: D.AIRSPEED_MAX_MPS, clamped: true };
    const v = D.AIRSPEED_V0_MPS * Math.sqrt(D.AIRSPEED_CURVE_K_DEG / d);
    if (v < D.AIRSPEED_MIN_MPS) return { v: D.AIRSPEED_MIN_MPS, clamped: true };
    if (v > D.AIRSPEED_MAX_MPS) return { v: D.AIRSPEED_MAX_MPS, clamped: true };
    return { v, clamped: false };
  };
  const alphaForTas = (v) => D.AIRSPEED_CURVE_K_DEG * (D.AIRSPEED_V0_MPS / v) ** 2 - D.AIRSPEED_CURVE_K_DEG;

  // ---- 本体のナビの判断の写し（.ino の位置の処理と newcourse の処理、sound.cpp の update_tone）----
  // パイロットの PONS（送信機。2Hz）と受信機（届いたフレームごと）の両方で使う。ms はその PONS の時計。
  class Nav {
    constructor() {
      this.a10k = AUTO10K_AWAY; this.truec = 0; this.dist = 0; this.steer = 0;
      this.win = []; this.dps = 0;
      this.ltt = 0; this.toneMs = -1e12; this.twUntil = -1e12;
      this.cwi = 0; this.cwMs = 0; this.cwFiredMs = -1e12;
      this.lastLat = NaN; this.lastLon = NaN;
    }
    step(ms, p) {
      let fired = false;
      // Auto10km の折り返し（新しい位置のとき・fix のときだけ）
      if (p.fix && (p.lat !== this.lastLat || p.lon !== this.lastLon)) {
        this.lastLat = p.lat; this.lastLon = p.lon;
        const d = distKm(p.lat, p.lon, SITE.PLA_LAT, SITE.PLA_LON);
        if (this.a10k === AUTO10K_AWAY && d > auto10kTurnKm) this.a10k = AUTO10K_INTO;
        if (this.a10k === AUTO10K_INTO && d < auto10kBackKm) this.a10k = AUTO10K_AWAY;
      }
      // nav_update（目的地は PLATHOME。AWAY は 180° 反転）
      const b = bearing(p.lat, p.lon, SITE.PLA_LAT, SITE.PLA_LON);
      this.truec = this.a10k === AUTO10K_AWAY ? norm360(b + 180) : b;
      this.dist = distKm(p.lat, p.lon, SITE.PLA_LAT, SITE.PLA_LON);
      this.steer = norm180(this.truec - p.trk);
      // update_degpersecond（4 サンプルの窓）
      if (this.win.length && ms - this.win[this.win.length - 1].ms <= 0) this.win = [];
      this.win.push({ ms, trk: p.trk });
      if (this.win.length >= numSamples) {
        let tot = 0;
        for (let i = 1; i < numSamples; i++) {
          let d = this.win[i].trk - this.win[i - 1].trk;
          if (d < -180) d += 360; else if (d > 180) d -= 360;
          tot += d;
        }
        const el = this.win[numSamples - 1].ms - this.win[0].ms;
        this.dps = el > 0 ? tot * 1000 / el : 0;
        this.win.shift();
      }
      // update_tone（900ms に 1 回。最後に覚えた方位から 15° を越えたら方位変化の警告 8 秒）
      if (ms - this.toneMs >= 900) {
        this.toneMs = ms;
        if (Math.abs(norm180(p.trk - this.ltt)) > 15) {
          this.ltt = p.trk;
          if (p.gs > D.NAV_MIN_GS_MPS) this.twUntil = ms + 8000;
        }
      }
      // update_course_warning
      const dt = this.cwMs !== 0 ? (ms - this.cwMs) / 1000 : 0;
      this.cwMs = ms;
      if (!(dt <= 0 || dt > 3)) {
        if (!p.fix || p.gs < D.NAV_MIN_GS_MPS || p.numsat === 0) this.cwi = 0;
        else if ((this.dps > 0.5 && this.steer > 0) || (this.dps < -0.5 && this.steer < 0)) this.cwi -= 15 * Math.abs(this.dps) * dt;
        else if (Math.abs(this.steer) > 15) this.cwi += Math.min(Math.abs(this.steer), 90) * dt;
        else this.cwi = 0;
        this.cwi = clamp(this.cwi, 0, 900);
        if (this.cwi >= 900 && ms - this.cwFiredMs > 30000) { this.cwFiredMs = ms; this.cwi = 0; fired = true; }
      }
      return fired;
    }
  }

  // ---- 1) 機体（送信機）とボートを 0.5 秒ごとに動かす ----
  function simulate() {
    const R = makeRng(20261129);
    const dt = 0.5;
    const ep = [];
    const marks = { takeoff: T_TO, drop: DROP_AT, warn: null, flip: null, splash: null, end: null };
    const N = {
      tas: ou(R, 0.22, 45), hTgt: ou(R, 2.0, 120), vs: ou(R, 0.22, 6), kf: ou(R, 0.04, 1.5), roll: ou(R, 1.0, 1.2),
      pitch: ou(R, 0.5, 2.5), r: ou(R, 0.45, 2.0), bias: ou(R, 3.5, 90), trk: ou(R, 0.5, 1.0), gs: ou(R, 0.05, 1.0),
      pe: ou(R, 0.3, 10), pn: ou(R, 0.3, 10), wSpd: ou(R, 0.3, 400), wDir: ou(R, 10, 600), wErrS: ou(R, 0.15, 30),
      wErrD: ou(R, 5, 30), ns: ou(R, 1.2, 120), hacc: ou(R, 0.15, 60), sacc: ou(R, 0.03, 20), galt: ou(R, 1.0, 60),
      press: ou(R, 0.15, 600), trim: ou(R, 0.06, 300), yawErr: ou(R, 0.8, 20), acc: ou(R, 0.4, 40), batt: ou(R, 0.003, 30),
      boat: ou(R, 40, 150), fade: ou(R, 3, 20),
    };
    const nav = new Nav();
    let phase = 'plat';
    // 台の上の位置: プラットホームの座標の 8 m 後ろ（台の先端が座標）
    let e = 8 * Math.sin(112 * RAD), n = 8 * Math.cos(112 * RAD), ve = 0, vn = 0;
    let psi = STALE_TRK, r = 0, V = 0, h = H_PLAT, vs = 0;
    let gsRep = 0, trkRep = STALE_TRK, yawAcc = 180, yawVal = STALE_TRK + 3, initRun = 0, accGrow = 0;
    let tAir = null, turnDir = -1, react = null, fatigue = null, hFat = 0, desHold = RUNWAY_HDG, tWind = null;
    const thHist = [], gaHist = [];
    // ボートは台の左前の湖の上で、飛ぶ道を空けて待つ
    let be = 120 * Math.sin(250 * RAD), bn = 120 * Math.cos(250 * RAD);
    for (let k = -24; ; k++) {
      const t = k * dt;
      if (marks.end !== null && t > marks.end) break;
      // ★ 筋書きを変えて折り返さない・着水しないことになっても、ここで止める（止まらないとページが固まる）
      if (marks.end === null && t > 3 * 3600) { marks.end = t; break; }
      for (const key in N) N[key].step(dt);
      const wSpd = clamp(1.7 + N.wSpd.x, 0.8, 2.8), wTo = 190 + N.wDir.x;
      const We = wSpd * Math.sin(wTo * RAD), Wn = wSpd * Math.cos(wTo * RAD);
      const latTrue = toLat(n), lonTrue = toLon(e);
      // パイロットの PONS（前の測位の値で判断する）
      const fired = nav.step(Math.round(t * 1000) + 1e7, { lat: latTrue, lon: lonTrue, gs: gsRep, trk: trkRep, fix: true, numsat: 29 });
      if (fired && t > DISTRACT_AT && marks.warn === null) { marks.warn = t; react = t + 4; }
      if (marks.flip === null && nav.a10k === AUTO10K_INTO) { marks.flip = t; turnDir = nav.steer < 0 ? -1 : 1; }
      let theta, phi;
      if (phase === 'plat') {
        ve = vn = 0;
        gsRep = Math.min(0.12, Math.abs(N.gs.x));
        h = H_PLAT; vs = 0;
        theta = 1.6 + 0.07 * N.pitch.x; phi = 0.9 + 0.05 * N.roll.x;
        yawVal += 0.004 * dt;
        if (t >= T_TO) phase = 'run';
      }
      if (phase === 'run') {
        const tr = t - T_TO, vr = 1.6 * tr;
        ve = vr * Math.sin(RUNWAY_HDG * RAD); vn = vr * Math.cos(RUNWAY_HDG * RAD);
        gsRep = Math.max(0, vr + N.gs.x);
        if (vr > 0.6) trkRep = norm360(RUNWAY_HDG + 0.8 * N.trk.x);
        theta = 1.6 + 0.9 * tr / 3.6; phi = 0.9 + 0.1 * N.roll.x;
        if (tr >= 3.6) {
          phase = 'air'; tAir = t; V = 6.3;
          const cross = We * Math.cos(RUNWAY_HDG * RAD) - Wn * Math.sin(RUNWAY_HDG * RAD);
          psi = RUNWAY_HDG - Math.asin(clamp(cross / V, -0.9, 0.9)) / RAD;
        }
      }
      if (phase === 'air') {
        const ta = t - tAir;
        // 行きたい対地の方位
        let des;
        if (marks.flip !== null && t < marks.flip + 2.5) des = desHold;
        else if (marks.flip !== null) des = nav.truec + 0.8 * N.bias.x;
        else if (t < T_TO + 15) des = RUNWAY_HDG;
        else {
          des = RUNWAY_HDG + (OUT_HDG - RUNWAY_HDG) * smooth((t - T_TO - 15) / 70);
          const w = 0.85 * clamp((t - T_TO - 60) / 240, 0, 1);
          des += w * norm180(nav.truec - des) + N.bias.x * clamp((t - T_TO - 30) / 60, 0, 1);
          // よそ見（右へ 16°）。コース警告を聞いてから 4 秒で戻し始める。鳴らなくても 90 秒で戻す
          let off = 16 * smooth((t - DISTRACT_AT) / 15);
          const back = react !== null ? react : DISTRACT_AT + 90;
          if (t > back) off *= 1 - smooth((t - back) / 12);
          if (t > DISTRACT_AT) des += off;
          desHold = des;
        }
        const trkTrue = atan2deg(ve, vn);
        let err = norm180(des - trkTrue);
        if (marks.flip !== null && t < marks.flip + 150 && Math.abs(err) > 100) err = turnDir * Math.abs(err);
        const rMax = Math.abs(err) > 50 ? 3.0 : 1.4;
        r += (clamp(0.07 * err, -rMax, rMax) - r) * dt / 1.5;
        const rEff = r + N.r.x;
        psi = norm360(psi + rEff * dt);
        if (fatigue === null && marks.flip !== null && t > marks.flip + FATIGUE_AFTER_FLIP) { fatigue = t; hFat = h; }
        const vMean = fatigue !== null ? 7.0 - 0.4 * smooth((t - fatigue) / 120) : 7.0;
        V = vMean + N.tas.x + (ta < 8 ? (6.3 - 7.0) * (1 - ta / 8) : 0);
        ve = V * Math.sin(psi * RAD) + We; vn = V * Math.cos(psi * RAD) + Wn;
        // 高さ: 台から飛び出して 3 m ほど沈み、あとはゆっくり上下する。疲れたら湖面へ
        if (ta < 5) vs = -1.0 * Math.sin(Math.PI * ta / 5);
        else {
          const tgt = fatigue !== null ? hFat * (1 - smooth((t - fatigue) / 150)) : clamp(5.5 + N.hTgt.x, 2.0, 11.0);
          let v = clamp(0.02 * (tgt - h), -0.35, 0.35) + N.vs.x;
          if (h < 1.5 && fatigue === null) v += 0.25;
          if (fatigue !== null) v -= 0.12;
          vs = clamp(v, -1.1, 1.0);
        }
        h += vs * dt;
        phi = Math.atan(V * rEff * RAD / 9.81) / RAD + N.roll.x + 0.15;
        const gamma = Math.asin(clamp(vs / V, -1, 1)) / RAD;
        theta = alphaForTas(V) + gamma + N.pitch.x;
        // ヨーの精度: 曲がると良くなり、まっすぐが続くと少しずつ育つ
        accGrow = Math.max(0, accGrow + 0.012 * dt - 0.5 * Math.abs(rEff) * dt);
        yawAcc += (clamp(4.6 + accGrow + N.acc.x, 3.2, 9.4) - yawAcc) * dt / 15;
        yawVal = psi + N.yawErr.x * Math.min(1, yawAcc / 6);
        gsRep = Math.hypot(ve, vn) + N.gs.x;
        trkRep = norm360(atan2deg(ve, vn) + N.trk.x);
        if (fatigue !== null && h <= 0.15) { phase = 'water'; marks.splash = t; marks.end = t + 95; h = 0.1; }
      } else if (phase === 'water') {
        const tw = t - marks.splash;
        if (tw < 6) { const f = Math.exp(-dt / 0.9); ve *= f; vn *= f; }
        else {
          ve += (0.22 * Math.sin(wTo * RAD) - ve) * dt / 20 + 0.02 * R.n();
          vn += (0.22 * Math.cos(wTo * RAD) - vn) * dt / 20 + 0.02 * R.n();
        }
        const h0 = h;
        h = 0.1 + 0.08 * Math.sin(2 * Math.PI * t / 2.7);
        vs = (h - h0) / dt;
        phi = 4.5 + 0.6 * N.roll.x; theta = -5.0 + 0.5 * N.pitch.x;
        psi = norm360(psi + 0.8 * R.n() * dt);
        yawVal = psi;
        yawAcc = Math.min(14, yawAcc + 0.025 * dt);
        gsRep = Math.hypot(ve, vn) + 0.5 * Math.abs(N.gs.x);
        trkRep = gsRep < 0.5 ? norm360(trkRep + 6 * R.n()) : norm360(atan2deg(ve, vn) + N.trk.x);
      }
      e += ve * dt; n += vn * dt;
      // ヨーが決まる（ESKF_YAW_INIT_CORR_MIN_SPEED_MPS 2.0 以上が 1 秒続いたら。台の上を前向きに走ったときだけ）
      if (yawAcc >= 179) {
        initRun = gsRep >= 2.0 ? initRun + dt : 0;
        if (initRun >= 1.0) { yawAcc = 14; yawVal = trkRep + 1.5; }
      }
      // 平均ピッチ・平均迎角（10 秒の移動平均）と推定 IAS*
      thHist.push(theta); gaHist.push(phase === 'air' ? Math.asin(clamp(vs / Math.max(V, 1), -1, 1)) / RAD : 0);
      if (thHist.length > 20) { thHist.shift(); gaHist.shift(); }
      const pavg = thHist.reduce((a, b) => a + b, 0) / thHist.length;
      const alpha = pavg - gaHist.reduce((a, b) => a + b, 0) / gaHist.length;
      const tas = tasFromAlpha(alpha);
      // 風の推定（飛んでからヨーが確かになって 40 秒。着水したら出さない）
      let wind = { ok: false, spd: 0, dir: 0 };
      if (phase === 'air' && t > tAir + 40 && yawAcc < 10) {
        if (tWind === null) tWind = t;
        const dec = Math.exp(-(t - tWind) / 25);
        wind = { ok: true, spd: clamp(wSpd + N.wErrS.x + 0.7 * dec, 0, 25), dir: norm360(wTo + N.wErrD.x - 28 * dec) };
      }
      // ボート: 機体の後ろ 100 m・左 35 m を追う（着水したら横 9 m まで寄る）
      if (phase !== 'plat') {
        const a = trkRep * RAD;
        let te, tn, vmax;
        if (phase === 'water') { te = e + 9 * Math.sin(a + 2.1); tn = n + 9 * Math.cos(a + 2.1); vmax = 2.5; }
        else {
          const back = clamp(100 + N.boat.x, 45, 230), side = 35;
          te = e - back * Math.sin(a) - side * Math.cos(a); tn = n - back * Math.cos(a) + side * Math.sin(a); vmax = 9.5;
        }
        // 機体の速さに合わせて走り、ずれの分だけ寄せる（寄せるだけだと速さの分 70 m ほど遅れる）
        let bve = (phase === 'water' ? 0 : ve) + (te - be) / 12, bvn = (phase === 'water' ? 0 : vn) + (tn - bn) / 12;
        const bs = Math.hypot(bve, bvn);
        if (bs > vmax) { bve *= vmax / bs; bvn *= vmax / bs; }
        be += bve * dt; bn += bvn * dt;
      }
      const vb = 4.06 - 0.16 * (Math.max(0, t) / 2900) + N.batt.x;
      ep.push({
        t, phase,
        lat: toLat(n + N.pn.x), lon: toLon(e + N.pe.x), gs: Math.max(0, gsRep), trk: trkRep,
        kfAlt: WATER_ALT + h + 0.3 * N.kf.x, gAlt: WATER_ALT + h + 0.9 + N.galt.x, vs: vs + N.kf.x,
        press: 1003.2 + N.press.x - h * 0.1185,
        roll: phi, pitch: theta, yaw: norm360(yawVal), yawAcc, pavg, alpha, tas: tas.v, clamped: tas.clamped, wind,
        trim: 0.12 + N.trim.x, numsat: Math.round(clamp(29.6 + N.ns.x, 24, 32)), hacc: clamp(1.05 + N.hacc.x, 0.7, 1.7),
        sacc: clamp(0.11 + N.sacc.x, 0.05, 0.25),
        batt: clamp(Math.trunc((vb - D.BAT_ZERO_VOLTAGE) / (D.BAT_FULL_VOLTAGE - D.BAT_ZERO_VOLTAGE) * 100), 0, 100),
        boatLat: toLat(bn), boatLon: toLon(be), fade: N.fade.x,
      });
    }
    return { ep, marks };
  }

  // ---- LinkTelem を詰める（live.js の decodeLT の逆。lora_link/link_proto.h の並び）----
  function encodeLT(t) {
    const b = new Uint8Array(LINKTELEM_SIZE), dv = new DataView(b.buffer);
    b[0] = 0x50; b[1] = 0x4C; b[2] = t.ver; b[3] = t.type || 0;
    dv.setUint16(4, t.seq, true); b[6] = t.group; b[7] = t.scale_index; dv.setUint16(8, t.dest_id, true);
    dv.setUint16(10, t.year, true); b[12] = t.month; b[13] = t.day; b[14] = t.hour; b[15] = t.minute; b[16] = t.second; b[17] = t.centi;
    dv.setInt32(18, t.lat_1e7, true); dv.setInt32(22, t.lon_1e7, true); dv.setUint16(26, t.gs_cms, true); dv.setUint16(28, t.track_cdeg, true);
    dv.setInt16(30, t.gnss_alt_dm, true); dv.setInt16(32, t.kf_alt_dm, true); dv.setInt16(34, t.kf_vs_cms, true); dv.setUint16(36, t.press_dpa, true);
    dv.setInt16(38, t.roll_cdeg, true); dv.setInt16(40, t.pitch_cdeg, true); dv.setUint16(42, t.yaw_cdeg, true);
    dv.setInt16(44, t.pitch_avg_cdeg, true); dv.setInt16(46, t.roll_trim_cdeg, true); b[48] = t.yaw_acc95_deg;
    b[49] = t.wind_dmps; dv.setUint16(50, t.wind_dir_cdeg, true); b[52] = t.tas_dmps; b[53] = t.tas_flags;
    b[54] = t.batt; b[55] = t.numsat; dv.setUint16(56, t.hacc_dm, true); dv.setUint16(58, t.sacc_cms, true); b[60] = t.fixflags;
    dv.setInt8(61, t.dest_index); b[62] = t.nav_mode; dv.setUint16(63, t.have, true); dv.setUint16(65, t.status, true);
    dv.setInt16(67, t.alpha_avg_cdeg, true);
    return b;
  }
  const hex = (b) => Array.from(b, (x) => (x < 16 ? '0' : '') + x.toString(16)).join('');
  const cdeg = (d) => Math.round(norm360(d) * 100) % 36000;
  const i16 = (x) => clamp(Math.round(x), -32768, 32767);

  // 送信機が詰める 1 発（測位の値から。回転枠の振り分けは受信機の側で）
  function senderTelem(p, seq, utcMs) {
    const d = new Date(utcMs);
    let have = RH.GS | RH.TTRACK | RH.GNSSALT | RH.KFALT | RH.KFVS | RH.PRESS | RH.DATE | RH.NUMSAT | RH.ATT | RH.ATT_YAW |
      RH.ATT_AVG | RH.ATT_TRIM | RH.TAS | RH.ALPHA;
    if (p.wind.ok) have |= RH.ATT_WIND;
    return {
      ver: LINK_PROTO_VER, type: 0, seq: seq & 0xFFFF, group: 0, scale_index: 3, dest_id: 0x4C1D,
      year: d.getUTCFullYear(), month: d.getUTCMonth() + 1, day: d.getUTCDate(), hour: d.getUTCHours(), minute: d.getUTCMinutes(),
      second: d.getUTCSeconds(), centi: Math.floor(d.getUTCMilliseconds() / 10),
      lat_1e7: Math.round(p.lat * 1e7), lon_1e7: Math.round(p.lon * 1e7), gs_cms: clamp(Math.round(p.gs * 100), 0, 65535),
      track_cdeg: cdeg(p.trk), gnss_alt_dm: i16(p.gAlt * 10), kf_alt_dm: i16(p.kfAlt * 10), kf_vs_cms: i16(p.vs * 100),
      press_dpa: Math.round(p.press * 10), roll_cdeg: i16(p.roll * 100), pitch_cdeg: i16(p.pitch * 100), yaw_cdeg: cdeg(p.yaw),
      pitch_avg_cdeg: i16(p.pavg * 100), roll_trim_cdeg: i16(p.trim * 100), yaw_acc95_deg: clamp(Math.round(p.yawAcc), 0, 180),
      wind_dmps: p.wind.ok ? clamp(Math.round(p.wind.spd * 10), 0, 255) : 0, wind_dir_cdeg: p.wind.ok ? cdeg(p.wind.dir) : 0,
      tas_dmps: clamp(Math.round(p.tas * 10), 0, 255), tas_flags: LINK_TAS_HDR | (p.clamped ? LINK_TAS_CLAMPED : 0),
      batt: 1 + p.batt, numsat: p.numsat, hacc_dm: Math.round(p.hacc * 10), sacc_cms: Math.round(p.sacc * 100), fixflags: 1,
      dest_index: 0, nav_mode: DMODE_AUTO10K, have, status: 0, alpha_avg_cdeg: i16(p.alpha * 100),
    };
  }
  // 回転枠で運ぶ欄（受信機は届いた枠の分だけ覚え直す。それ以外の欄は毎回の「核」）
  const SLOT_FIELDS = {
    [SLOT.DATE]: ['year', 'month', 'day', 'hour'],
    [SLOT.WIND]: ['wind_dmps', 'wind_dir_cdeg'], [SLOT.WIND2]: ['wind_dmps', 'wind_dir_cdeg'],
    [SLOT.TRIM]: ['roll_trim_cdeg', 'yaw_acc95_deg', 'status'],
    [SLOT.HACC]: ['hacc_dm'],
    [SLOT.ALTV]: ['batt', 'gnss_alt_dm'],
    [SLOT.PRESS]: ['press_dpa', 'scale_index', 'pitch_avg_cdeg', 'yaw_acc95_deg', 'status'],
    [SLOT.NAV]: ['sacc_cms', 'dest_id', 'dest_index', 'nav_mode'],
  };
  const SLOT_HAVE = { [SLOT.DATE]: RH.DATE, [SLOT.WIND]: RH.ATT_WIND, [SLOT.WIND2]: RH.ATT_WIND, [SLOT.TRIM]: RH.ATT_TRIM,
    [SLOT.ALTV]: RH.GNSSALT, [SLOT.PRESS]: RH.PRESS | RH.ATT_AVG };
  const SLOT_HAVE_ALL = RH.DATE | RH.ATT_WIND | RH.ATT_TRIM | RH.GNSSALT | RH.PRESS | RH.ATT_AVG;

  // ---- 2) 電波と受信機（受けたフレームから LT・LN、1 秒ごとに LS）----
  function buildRows(sim, utc0Ms) {
    const R = makeRng(77);
    const ep = sim.ep, t0 = ep[0].t;
    const epAt = (ts) => ep[clamp(Math.floor((ts - t0) / 0.5 + 1e-9), 0, ep.length - 1)];
    const end = sim.marks.end;
    const out = [];
    const push = (ts, line, ls) => { if (ts >= 0) out.push({ t: Math.round(ts * 1000), line, ls: !!ls }); };
    const utcAt = (ts) => utc0Ms + Math.round(ts * 1000);

    // 始まり（PONS:LIVE,ON への返事と一覧。live.cpp の send_ok・dump_step）
    let k = 0;
    const dump = (line) => push(0.002 * k++, line);
    dump(`PONS:LIVE,OK,ON,1,${LINK_PROTO_VER},${LINKTELEM_SIZE},0,6,8,1000,DEMO`);
    DESTS.forEach((d, i) => dump(`PONS:LIVE,DEST,${i},${d[1].toFixed(7)},${d[2].toFixed(7)},${d[0]}`));
    const S = SITE;
    dump(`PONS:LIVE,PILON,${[S.PLA_LAT, S.PLA_LON, S.PILON_NORTH_LAT, S.PILON_NORTH_LON, S.PILON_SOUTH_LAT, S.PILON_SOUTH_LON,
      S.PILON_1KM_LAT, S.PILON_1KM_LON, S.TAKESHIMA_LAT, S.TAKESHIMA_LON].map((v) => v.toFixed(7)).join(',')}`);
    let nMaps = 0;
    for (const [kind, list] of [['F', FLASHMAPS], ['X', SDMAPS]]) {
      list.forEach(([name, c], i) => {
        const np = c.length / 2;
        dump(`PONS:LIVE,MAP,${kind},${i},${np},${name}`);
        nMaps++;
        for (let p = 0; p < np; p += 7) {
          const pts = [];
          for (let q = p; q < Math.min(np, p + 7); q++) pts.push(c[q * 2 + 1].toFixed(7), c[q * 2].toFixed(7));
          dump(`PONS:LIVE,MP,${kind},${i},${p},${pts.join(',')}`);
        }
      });
    }
    dump(`PONS:LIVE,DUMP_END,${DESTS.length},${nMaps}`);

    // 送信（1000ms ＋ ループの遅れ）。受けたかどうかは距離と途切れの筋書きで
    const ev = [];
    let seq = 1873;
    for (let tx = t0 + 0.37; tx <= end; tx += 1.0 + (5 + 33 * R.u()) / 1000) {
      seq++;
      const p = epAt(tx);
      const d = distKm(p.lat, p.lon, p.boatLat, p.boatLon) * 1000;
      // 受信強度: 200 m で 2 本（−88）・350 m で 0〜1 本（link.cpp の実測）。アンテナの向きでゆっくり、1 発ごとに少し揺れる
      const rssi = Math.round(clamp(-88 - 49 * Math.log10(Math.max(d, 12) / 200) + p.fade + 2.2 * R.n(), -120, -40));
      const lost = (tx >= DROP_AT && tx < DROP_AT + DROP_S) || R.u() < 0.008 + 1 / (1 + Math.exp((rssi + 104) / 2));
      if (!lost) ev.push({ t: tx + 0.072, kind: 'rx', seq, p, rssi, utc: utcAt(Math.floor(tx * 2) / 2) });
    }
    for (let ls = t0 + 0.21; ls <= end; ls += 1.0) ev.push({ t: ls + 0.003 * R.u(), kind: 'ls' });
    ev.sort((a, b) => a.t - b.t);

    // 受信機の状態（LIVE を始める前から受けている）
    const RX0 = 2431000 + Math.floor(1000 * R.u());
    const msAt = (ts) => RX0 + Math.round(ts * 1000);
    const nav = new Nav();
    const rx = {
      lt: null, known: 0xFF, slotHave: 0, lastSeq: -1, lastRxMs: 0, rxCount: 712, miss: 9, hist: [],
      air: false, runOn: false, runMs: 0, leaving: false, yawHeld: false, hcHeld: false, last: null,
      mg: { all: 1.42, ah: 0, am: 0, m5: 1.42, m5h: 0, m5m: 0, m5ms: 0, prev: -1 },
    };
    // MaxGS は台へ運び上げたときの小走り（12 分前）
    {
      const j = new Date(utcAt(-720) + 9 * 3600 * 1000);
      rx.mg.ah = rx.mg.m5h = j.getUTCHours(); rx.mg.am = rx.mg.m5m = j.getUTCMinutes(); rx.mg.m5ms = msAt(-720);
    }
    const jstHM = (ts) => { const j = new Date(utcAt(ts) + 9 * 3600 * 1000); return [j.getUTCHours(), j.getUTCMinutes()]; };
    for (const e of ev) {
      const ms = msAt(e.t);
      if (e.kind === 'ls') {
        const receiving = rx.lastRxMs !== 0 && ms - rx.lastRxMs < nosignalMs;
        const win = rx.hist.filter((h) => ms - h.ms <= nosignalMs);
        const avg = win.length ? Math.trunc(win.reduce((a, h) => a + h.rssi, 0) / win.length) : 0;
        const margin = (receiving && avg !== 0) ? clamp(avg - rssiFloorSf8, -99, 99) : 0;
        const bars = margin === 0 ? 0 : margin >= 30 ? 3 : margin >= 20 ? 2 : margin >= 10 ? 1 : 0;
        const p = epAt(e.t);
        const dist = (receiving && rx.last) ? Math.round(distKm(p.boatLat, p.boatLon, rx.last.lat, rx.last.lon) * 1000) : -1;
        const age = rx.lastRxMs ? ms - rx.lastRxMs : -1;
        push(e.t, `PONS:LS,${receiving ? '01' : '00'},${age},${avg},${bars},${rx.rxCount & 0xFFFF},${rx.miss},${dist},1000,{L},0`, true);
        continue;
      }
      // ---- 受けた 1 発 ----
      if (rx.lastSeq >= 0) { const d = (e.seq - rx.lastSeq) & 0xFFFF; if (d > 1 && d < 1000) rx.miss += d - 1; }
      rx.lastSeq = e.seq; rx.rxCount++; rx.lastRxMs = ms;
      rx.hist.push({ ms, rssi: e.rssi });
      while (rx.hist.length && ms - rx.hist[0].ms > nosignalMs) rx.hist.shift();
      const st = senderTelem(e.p, e.seq, e.utc);
      const slot = e.seq & 7;
      // 最初に受けた 1 発で全部の欄を覚える（LIVE の前から受けている受信機）。回転枠の have もその 1 発の値から
      if (!rx.lt) { rx.lt = Object.assign({}, st); rx.slotHave = st.have & SLOT_HAVE_ALL; }
      for (const key in st) {
        let inSlot = false;
        for (const s in SLOT_FIELDS) if (SLOT_FIELDS[s].includes(key)) { inSlot = true; break; }
        if (!inSlot) rx.lt[key] = st[key];
      }
      for (const key of SLOT_FIELDS[slot]) rx.lt[key] = st[key];
      rx.known |= 1 << slot;
      if (SLOT_HAVE[slot] !== undefined) rx.slotHave = (rx.slotHave & ~SLOT_HAVE[slot]) | (st.have & SLOT_HAVE[slot]);
      rx.lt.have = (st.have & ~SLOT_HAVE_ALL) | rx.slotHave;
      const lt = rx.lt;
      const view = { lat: lt.lat_1e7 / 1e7, lon: lt.lon_1e7 / 1e7, gs: lt.gs_cms / 100, trk: lt.track_cdeg / 100, fix: true, numsat: lt.numsat };
      rx.last = view;
      push(e.t, `PONS:LT,${ms},${slot},${(rx.known & 0xFF).toString(16).padStart(2, '0')},${hex(encodeLT(lt))}`);
      // 受信機のナビ（届いたフレームごと）・IAS* の地上と飛行中（tas_tick。受けた時刻で数える）・MaxGS
      nav.step(ms, view);
      {
        const gs = view.gs;
        const toward = rx.air ? (gs < D.TAS_GND_GS_MPS) : (gs >= D.TAS_AIR_GS_MPS);
        const hold = rx.air ? D.TAS_LAND_HOLD_MS : D.TAS_SWITCH_HOLD_MS;
        if (!toward) { rx.runOn = false; rx.leaving = false; }
        else if (!rx.runOn) { rx.runOn = true; rx.runMs = ms; rx.leaving = !rx.air; }
        else {
          if (ms - rx.runMs >= hold) { rx.air = !rx.air; rx.runOn = false; }
          rx.leaving = !rx.air && rx.runOn;
        }
      }
      {
        const g = rx.mg, [jh, jm] = jstHM(e.t);
        if (g.prev >= 0) {
          const v = Math.min(g.prev, view.gs);
          if (v > g.all) { g.all = v; g.ah = jh; g.am = jm; }
          if (v > g.m5) { g.m5 = v; g.m5h = jh; g.m5m = jm; g.m5ms = ms; }
          else if (ms - g.m5ms > 5 * 60 * 1000) { g.m5 = v; g.m5h = jh; g.m5m = jm; g.m5ms = ms; }
        }
        g.prev = view.gs;
      }
      // ---- 画面の判断（LN。受信機が描いたあと）----
      const lnT = e.t + (28 + 40 * R.u()) / 1000, lnMs = msAt(lnT);
      const accKnown = (rx.known & ((1 << SLOT.TRIM) | (1 << SLOT.PRESS))) !== 0;
      const acc = lt.yaw_acc95_deg;
      rx.yawHeld = accKnown && (rx.yawHeld ? acc < D.ESKF_YAW_TRUST_95_DEG + D.ESKF_YAW_TRUST_HYST_DEG : acc < D.ESKF_YAW_TRUST_95_DEG);
      rx.hcHeld = accKnown && (rx.hcHeld ? acc < D.ESKF_YAW_DRIFT_95_DEG + D.ESKF_YAW_TRUST_HYST_DEG : acc < D.ESKF_YAW_DRIFT_95_DEG);
      const egs = (accKnown && acc >= D.ESKF_YAW_ALIGN_ACC95_DEG) ? EGS_YAW_ALIGN : EGS_OK;
      const hdrKnown = accKnown;   // 送信機の大きい枠の設定（枠 2・6）
      const hdr = !hdrKnown ? HDR_TT : !rx.air ? HDR_TAS_GROUND : (lt.tas_flags & LINK_TAS_CLAMPED) ? HDR_TAS_CLAMP : HDR_TAS;
      const strike = egs === EGS_YAW_ALIGN ? HSTRIKE_YAW_ALIGN : hdr === HDR_TAS_GROUND ? HSTRIKE_GROUND : HSTRIKE_NONE;
      let wait = 0;
      if (rx.leaving) {
        const el = lnMs - rx.runMs;
        wait = el >= D.TAS_SWITCH_HOLD_MS ? 1 : Math.ceil((D.TAS_SWITCH_HOLD_MS - el) / 1000);
      }
      let f = LSF.ESKF_EN | LSF.VSI | LSF.VARIO_OK | LSF.NAV_VALID;
      if (rx.yawHeld) f |= LSF.YAW_REL;
      if (rx.hcHeld) f |= LSF.YAW_HC;
      if (rx.hcHeld && (lt.have & RH.ATT_WIND)) f |= LSF.WIND;
      if (nav.twUntil > lnMs) f |= LSF.TRACKWARN;
      if (lnMs - nav.cwFiredMs < 10000) f |= LSF.CWARN;
      if (rx.leaving) f |= LSF.LEAVING;
      const g = rx.mg;
      push(lnT, `PONS:LN,${lt.seq},${f.toString(16).padStart(4, '0')},${hdr},${strike},${wait},${egs},2,${nav.ltt.toFixed(2)},` +
        `${nav.steer.toFixed(2)},${nav.cwi.toFixed(1)},${nav.dps.toFixed(3)},${D.VARIO_DEADBAND_KF_MPS.toFixed(2)},0,${DMODE_AUTO10K},` +
        `${nav.a10k},${nav.truec.toFixed(2)},${nav.dist.toFixed(4)},${g.all.toFixed(2)},${g.ah},${g.am},${g.m5.toFixed(2)},${g.m5h},${g.m5m}`);
    }
    out.sort((a, b) => a.t - b.t);
    // LS の「書いた行」は、その行より前に書いた数（live.cpp の s_lines）
    out.forEach((r, i) => { if (r.ls) r.line = r.line.replace('{L}', String(i)); });
    return out.map((r) => ({ t: r.t, line: r.line }));
  }

  let cache = null;
  // デモの行を作る。scene は SCENES の key。nowMs（Date.now()）に、選んだ場面の時刻が来るように時計を合わせる。
  // 戻り値 rows は記録の再生と同じ { t: ms, line }。startAt はその場面までの ms（live.js が先まで一気に読む）
  function make(opts) {
    const o = opts || {};
    if (!cache) cache = simulate();
    const m = cache.marks;
    const seekS = {
      start: 0, takeoff: m.takeoff - 15, cruise: m.takeoff + 330,
      warn: m.warn !== null ? m.warn - 50 : m.takeoff + 600, turn: m.flip !== null ? m.flip - 50 : 0,
      splash: m.splash !== null ? m.splash - 45 : 0,
    }[o.scene] || 0;
    const nowMs = (o.nowMs !== undefined) ? o.nowMs : Date.now();
    const utc0 = Math.floor((nowMs - seekS * 1000) / 500) * 500;
    const sc = SCENES.find((s) => s.key === o.scene) || SCENES[0];
    return { rows: buildRows(cache, utc0), startAt: Math.round(seekS * 1000), scene: sc.key, label: sc.label,
      marks: Object.assign({}, m), durationMs: Math.round(m.end * 1000) };
  }

  global.LiveDemo = { make, SCENES, encodeLT, SITE, D };
})(typeof window !== 'undefined' ? window : globalThis);
