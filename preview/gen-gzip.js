// =============================================================================
// gen-gzip.js  -  buat ESP32C3_Communication/web_assets_gz.h dari file di data/
//
// Jalankan dari folder proyek (BalancingRobot):
//   node preview/gen-gzip.js
// WAJIB dijalankan setiap kali file di data/ diubah, SEBELUM compile/upload.
// Header lama tetap bisa di-compile, tetapi board akan menyajikan halaman lama.
//
// Hanya memakai modul bawaan Node.js: fs, path, zlib.
// =============================================================================
'use strict';
const fs = require('fs');
const path = require('path');
const zlib = require('zlib');

const sketchDir = path.resolve(__dirname, '..', 'ESP32C3_Communication');
const sourceDir = path.join(sketchDir, 'data');
const outFile = path.join(sketchDir, 'web_assets_gz.h');

// name = nama array C++; harus sama dengan yang dipakai rute di WiFiWeb.h
const ASSETS = [
  { file: 'index.html', name: 'index_html_gz' },
  { file: 'style.css',  name: 'style_css_gz' },
  { file: 'script.js',  name: 'script_js_gz' },
];

function toArrayLines(buf) {
  const lines = [];
  for (let i = 0; i < buf.length; i += 16) {
    lines.push('  ' + Array.from(buf.subarray(i, i + 16)).join(', ') + ',');
  }
  return lines.join('\n');
}

let totalIn = 0;
let totalOut = 0;
const parts = [];

for (const asset of ASSETS) {
  // CRLF -> LF agar hasil sama di Windows maupun sistem lain
  const text = fs.readFileSync(path.join(sourceDir, asset.file), 'utf8').replace(/\r\n/g, '\n');
  const raw = Buffer.from(text, 'utf8');
  const gz = zlib.gzipSync(raw, { level: 9 });
  totalIn += raw.length;
  totalOut += gz.length;
  console.log(`${asset.file.padEnd(12)} ${String(raw.length).padStart(6)} -> ${String(gz.length).padStart(6)} byte`);

  parts.push(
    `// data/${asset.file}: ${raw.length} byte -> ${gz.length} byte gzip\n` +
    `const uint8_t ${asset.name}[] PROGMEM = {\n${toArrayLines(gz)}\n};\n` +
    `const unsigned int ${asset.name}_len = ${gz.length};\n`
  );
}

const header =
  '// =============================================================================\n' +
  '// web_assets_gz.h  -  DIBUAT OTOMATIS oleh preview/gen-gzip.js\n' +
  '// JANGAN DIEDIT MANUAL. Ubah file di data/ lalu jalankan generator lagi.\n' +
  '// =============================================================================\n' +
  '#pragma once\n' +
  '#include <Arduino.h>\n\n' +
  parts.join('\n');

fs.writeFileSync(outFile, header, 'utf8');
console.log(`TOTAL        ${String(totalIn).padStart(6)} -> ${String(totalOut).padStart(6)} byte`);
console.log('ditulis: ' + path.relative(process.cwd(), outFile));
