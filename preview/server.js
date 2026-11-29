// =============================================================================
// server.js  -  preview dashboard di komputer TANPA ESP32
//
//   node preview/server.js            lalu buka http://localhost:8080/
//   PowerShell, ganti port:           $env:PORT = "8081"; node preview/server.js
//
// Contoh keadaan (data TIRUAN, bukan perilaku robot):
//   http://localhost:8080/scenario/armed     (bawaan, angka bergerak)
//   http://localhost:8080/scenario/tripped   jatuh
//   http://localhost:8080/scenario/lowbat    baterai rendah
//   http://localhost:8080/scenario/nolink    STM32 putus
//   http://localhost:8080/scenario/nodata    belum pernah ada data
//
// File di ESP32C3_Communication/data/ dibaca ulang tiap permintaan: cukup muat
// ulang halaman setelah mengedit. Preview ini menyajikan file ASLI (tanpa gzip),
// jadi TIDAK menguji web_assets_gz.h, rute firmware, atau memori ESP32.
// =============================================================================
'use strict';
const fs = require('fs');
const path = require('path');
const http = require('http');

const sourceDir = path.resolve(__dirname, '..', 'ESP32C3_Communication', 'data');
const PORT = Number(process.env.PORT) || 8080;

// Sama dengan rute di WiFiWeb.h
const ROUTES = {
  '/':          { file: 'index.html', type: 'text/html; charset=utf-8' },
  '/style.css': { file: 'style.css',  type: 'text/css; charset=utf-8' },
  '/script.js': { file: 'script.js',  type: 'application/javascript; charset=utf-8' },
};

const SCENARIOS = ['armed', 'tripped', 'lowbat', 'nolink', 'nodata'];
let scenario = 'armed';
let seq = 0;

// Tiruan sumber PID. Batas sama dengan PID_K*_MAX bawaan di STM32.
const POT = { kp: 8.4, ki: 1.2, kd: 0.215 };
const LIMIT = { kp: 20, ki: 50, kd: 1 };
let webMode = false;
let webGains = { ...POT };
let cmd = 0;   // sama dengan CmdState: 2 diterima, 3 di luar batas, 4 bukan mode web

// Tiruan teks konsol STM32 untuk terminal web
let termLog = '=== preview: teks tiruan ===\n';

// Bentuk harus sama dengan JSON dari webSendData() di WiFiWeb.h.
// flags: 1 IMU ok, 2 filter, 4 PID aktif, 8 kalibrasi, 16 encoder, 32 cutoff diisi, 64 baterai rendah
function mockData() {
  if (scenario === 'nodata') return { have: false, link: false, bad: 0 };

  const t = Date.now() / 1000;
  const d = {
    have: true, link: true, age: 40, seq: ++seq, bad: 0,
    state: 1, reason: 0,
    pitch: +(6 * Math.sin(t)).toFixed(2), rate: +(6 * Math.cos(t) * 5).toFixed(1),
    kp: 8.4, ki: 1.2, kd: 0.215, sp: -1.5,
    out: +(18 * Math.sin(t)).toFixed(1),
    mL: +(18 * Math.sin(t)).toFixed(1), mR: +(18 * Math.sin(t)).toFixed(1),
    rpmL: +(90 * Math.sin(t)).toFixed(1), rpmR: +(88 * Math.sin(t)).toFixed(1),
    vbat: 7.62, pct: 48, flags: 1 | 2 | 4 | 8 | 16,
    pkp: POT.kp, pki: POT.ki, pkd: POT.kd, cmd,
  };
  if (webMode) Object.assign(d, webGains, { flags: d.flags | 128 });
  if (scenario === 'tripped') {
    Object.assign(d, { state: 2, reason: 2, pitch: 41.3, out: 0, mL: 0, mR: 0, rpmL: 0, rpmR: 0 });
  } else if (scenario === 'lowbat') {
    Object.assign(d, { state: 2, reason: 6, vbat: 6.41, pct: 3, out: 0, mL: 0, mR: 0, flags: d.flags | 32 | 64 });
  } else if (scenario === 'nolink') {
    Object.assign(d, { link: false, age: 5200 });
  }
  return d;
}

const server = http.createServer((req, res) => {
  const url = new URL(req.url, 'http://localhost');

  // Tiruan rute POST di WiFiWeb.h
  if (req.method === 'POST' && (url.pathname === '/pid/source' || url.pathname === '/pid/gains')) {
    let body = '';
    req.on('data', chunk => { if (body.length < 1000) body += chunk; });
    req.on('end', () => {
      const params = new URLSearchParams(body);
      if (url.pathname === '/pid/source') {
        const toWeb = params.get('web') === '1';
        if (toWeb && !webMode) webGains = { ...POT };
        webMode = toWeb;
        cmd = 2;
      } else {
        const g = { kp: Number(params.get('kp')), ki: Number(params.get('ki')), kd: Number(params.get('kd')) };
        if (!webMode) cmd = 4;
        else if (Object.keys(g).some(k => !(g[k] >= 0 && g[k] <= LIMIT[k]))) cmd = 3;
        else { webGains = g; cmd = 2; }
      }
      res.writeHead(202, { 'Content-Type': 'text/plain' });
      res.end('dikirim');
    });
    return;
  }

  if (req.method === 'POST' && url.pathname === '/term') {
    let body = '';
    req.on('data', chunk => { if (body.length < 1000) body += chunk; });
    req.on('end', () => {
      const text = new URLSearchParams(body).get('cmd') || '';
      termLog += '> ' + text + '\n(preview: tidak ada STM32)\n';
      res.writeHead(202, { 'Content-Type': 'text/plain' });
      res.end('dikirim');
    });
    return;
  }

  if (req.method !== 'GET') { res.writeHead(405); res.end(); return; }

  if (url.pathname === '/term') {
    const from = Number(url.searchParams.get('from')) || 0;
    res.writeHead(200, { 'Content-Type': 'text/plain; charset=utf-8', 'X-Next': String(termLog.length) });
    res.end(termLog.slice(from <= termLog.length ? from : 0));
    return;
  }

  if (url.pathname === '/data') {
    res.writeHead(200, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' });
    res.end(JSON.stringify(mockData()));
    return;
  }

  const match = url.pathname.match(/^\/scenario\/(\w+)$/);
  if (match && SCENARIOS.includes(match[1])) {
    scenario = match[1];
    res.writeHead(302, { Location: '/' });
    res.end();
    return;
  }

  const route = ROUTES[url.pathname];
  if (route) {
    res.writeHead(200, { 'Content-Type': route.type, 'Cache-Control': 'no-store' });
    res.end(fs.readFileSync(path.join(sourceDir, route.file)));
    return;
  }

  res.writeHead(404, { 'Content-Type': 'text/plain' });
  res.end('tidak ditemukan');
});

// Hanya localhost: preview tidak perlu terlihat dari jaringan.
server.listen(PORT, '127.0.0.1', () => {
  console.log(`Preview: http://localhost:${PORT}/   (Ctrl+C untuk berhenti)`);
});
