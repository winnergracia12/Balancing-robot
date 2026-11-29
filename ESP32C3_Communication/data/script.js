// Dashboard: GET /data untuk tampilan; POST /pid/source dan /pid/gains untuk PID;
// GET/POST /term untuk terminal serial dan tombol kalibrasi.
// Bentuk JSON dibuat oleh webSendData() di WiFiWeb.h; tiruannya ada di preview/server.js.
// Yang ditampilkan sebagai "aktif" selalu nilai yang DILAPORKAN STM32, bukan isian form.
const POLL_MS = 200;   // selang pembaruan halaman
const STATES = [["DISARMED", ""], ["ARMED", "ok"], ["TRIPPED", "bad"]];
const REASONS = ["", "Dimatikan manual", "Jatuh (miring melebihi batas)", "Data IMU basi",
                 "Sudut tidak valid", "Fault driver", "Baterai rendah"];
// Indeks sama dengan CmdState di Communication.h
const CMD_TEXT = ["", "Mengirim ke robot...", "Diterima robot.",
                  "Ditolak: nilai di luar batas PID_*_MAX di STM32.",
                  "Ditolak: robot tidak dalam mode web.", "Ditolak robot.",
                  "Tidak ada balasan dari robot."];

const el = id => document.getElementById(id);
const set = (id, v) => { el(id).textContent = v; };
const fix = (v, n) => (v === null || v === undefined) ? "--" : v.toFixed(n);

let last = null;          // data terakhir
let formFilled = false;   // isian form sudah diawali dari nilai robot
let shownCmd = 0;         // status perintah yang sudah ditulis ke layar

function banner(text) {
  el("banner").style.display = text ? "block" : "none";
  set("banner", text);
  el("root").classList.toggle("stale", !!text);
}

function renderControls(d) {
  const online = !!(d && d.have && d.link);
  const web = !!(d && d.have && (d.flags & 128));
  const busy = !!(d && d.cmd === 1);

  set("src", !(d && d.have) ? "--" : web ? "WEB (potensiometer diabaikan)" : "potensiometer");
  el("srcbtn").textContent = web ? "Kembali ke potensiometer" : "Atur PID dari web";
  el("srcbtn").disabled = !online || busy;
  el("sendbtn").disabled = !online || busy;
  el("gainform").hidden = !web;

  if (web && !formFilled) {                 // sekali saja, agar tidak menimpa ketikan
    el("ikp").value = d.kp.toFixed(2);
    el("iki").value = d.ki.toFixed(2);
    el("ikd").value = d.kd.toFixed(3);
    formFilled = true;
  }
  if (!web) formFilled = false;

  set("potinfo", web ? "Potensiometer saat ini: Kp " + d.pkp.toFixed(2) +
      ", Ki " + d.pki.toFixed(2) + ", Kd " + d.pkd.toFixed(3) : "");
}

function render(d) {
  last = d;
  renderControls(d);
  if (!d.have) {
    banner("Belum ada data dari STM32. Cek kabel PA9 ke GPIO20 dan GND.");
    set("state", "--");
    el("state").className = "pill";
    set("reason", "");
    set("foot", "pesan rusak: " + d.bad);
    return;
  }
  banner(d.link ? "" : "STM32 tidak terhubung. Angka di bawah adalah data terakhir.");

  const s = STATES[d.state] || ["?", ""];
  const st = el("state");
  st.textContent = d.link ? s[0] : "--";
  st.className = "pill " + (d.link ? s[1] : "");
  set("reason", (d.state !== 1 && REASONS[d.reason]) ? REASONS[d.reason] : "");

  const f = d.flags;
  set("pitch", (f & 2) ? d.pitch.toFixed(1) + "°" : "--");
  el("stick").style.transform = "rotate(" + Math.max(-60, Math.min(60, d.pitch)) + "deg)";
  set("rate", fix(d.rate, 1));
  set("sp", fix(d.sp, 2));
  set("kp", fix(d.kp, 2));
  set("ki", fix(d.ki, 2));
  set("kd", fix(d.kd, 3));
  set("out", fix(d.out, 1));
  set("pidon", (f & 4) ? "AKTIF" : "NONAKTIF");
  set("mL", fix(d.mL, 1));
  set("mR", fix(d.mR, 1));
  set("rpmL", (f & 16) ? fix(d.rpmL, 1) : "--");
  set("rpmR", (f & 16) ? fix(d.rpmR, 1) : "--");
  set("vbat", fix(d.vbat, 2));
  set("pct", d.pct === null ? "--" : d.pct);
  // Tulis hanya saat berubah, agar pesan kesalahan isian tidak langsung tertimpa
  if (d.cmd !== shownCmd) {
    shownCmd = d.cmd;
    if (d.cmd) set("cmdmsg", CMD_TEXT[d.cmd] || "");
  }

  const note = el("batnote");
  if (d.vbat === null)   { note.textContent = "Baterai tidak terbaca."; note.className = "k"; }
  else if (f & 64)       { note.textContent = "BATERAI RENDAH"; note.className = "k bad"; }
  else if (!(f & 32))    { note.textContent = "Proteksi baterai belum diatur (cutoff kosong)."; note.className = "k warn"; }
  else                   { note.textContent = ""; note.className = "k"; }

  set("foot", "IMU " + ((f & 1) ? "OK" : "BERMASALAH") +
      " · gyro " + ((f & 8) ? "terkalibrasi" : "belum dikalibrasi") +
      " · pesan #" + d.seq + " · rusak " + d.bad);
}

async function post(url, params) {
  set("cmdmsg", CMD_TEXT[1]);
  try {
    const r = await fetch(url, { method: "POST", body: new URLSearchParams(params) });
    if (r.ok) shownCmd = -1;                      // tampilkan status berikutnya
    else set("cmdmsg", "Gagal: " + await r.text());
  } catch (e) {
    set("cmdmsg", "Gagal: tidak tersambung ke ESP32.");
  }
}

el("srcbtn").addEventListener("click", () => {
  if (!last || !last.have) return;
  const web = !!(last.flags & 128);
  if (web) {
    // Kembali ke pot mengubah gain: tunjukkan dulu nilainya
    const ok = confirm("Kembali ke potensiometer? Gain akan berubah menjadi Kp " +
        last.pkp.toFixed(2) + ", Ki " + last.pki.toFixed(2) + ", Kd " + last.pkd.toFixed(3) + ".");
    if (!ok) return;
  }
  post("/pid/source", { web: web ? "0" : "1" });
});

el("gainform").addEventListener("submit", event => {
  event.preventDefault();
  const values = {};
  for (const name of ["kp", "ki", "kd"]) {
    const text = el("i" + name).value.trim().replace(",", ".");   // terima koma desimal
    const number = Number(text);
    if (text === "" || !isFinite(number) || number < 0) {
      set("cmdmsg", "Isi " + name + " dengan angka tidak negatif.");
      return;
    }
    values[name] = String(number);
  }
  post("/pid/gains", values);
});

// ---------------- Terminal serial dan kalibrasi ----------------
const TERM_KEEP = 8000;   // karakter yang disimpan di layar
let termNext = 0;
let termLine = "";        // baris yang belum lengkap (untuk mencari hasil kalibrasi)

function termAppend(text) {
  const box = el("term");
  const atEnd = box.scrollHeight - box.scrollTop - box.clientHeight < 20;
  box.textContent = (box.textContent + text).slice(-TERM_KEEP);   // textContent: bukan HTML
  if (atEnd) box.scrollTop = box.scrollHeight;

  const lines = (termLine + text).split("\n");
  termLine = lines.pop();
  for (const line of lines)
    if (line.startsWith("[CAL]") || line.startsWith("[ZERO]")) set("calmsg", line);
}

async function sendCommand(cmd, msgId) {
  try {
    const r = await fetch("/term", { method: "POST", body: new URLSearchParams({ cmd }) });
    set(msgId, r.ok ? "Dikirim: " + cmd : "Gagal: " + await r.text());
  } catch (e) {
    set(msgId, "Gagal: tidak tersambung ke ESP32.");
  }
}

el("calgyro").addEventListener("click", () => sendCommand("CAL", "calmsg"));
el("calzero").addEventListener("click", () => sendCommand("ZERO CAL", "calmsg"));
el("termform").addEventListener("submit", event => {
  event.preventDefault();
  const cmd = el("termcmd").value.trim();
  if (!cmd) return;
  el("termcmd").value = "";
  sendCommand(cmd, "termmsg");
});

async function pollTerm() {
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), 1500);
  try {
    const r = await fetch("/term?from=" + termNext, { cache: "no-store", signal: ctl.signal });
    if (r.ok) {
      const text = await r.text();
      termNext = Number(r.headers.get("X-Next")) || 0;
      if (text) termAppend(text);
    }
  } catch (e) {
    // status sambungan sudah ditampilkan oleh poll()
  } finally {
    clearTimeout(timer);
    setTimeout(pollTerm, 300);
  }
}
pollTerm();

async function poll() {
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), 1500);
  try {
    const r = await fetch("/data", { cache: "no-store", signal: ctl.signal });
    render(await r.json());
  } catch (e) {
    banner("Tidak tersambung ke ESP32. Cek Wi-Fi ponsel.");
    set("state", "--");
    el("state").className = "pill";
    el("srcbtn").disabled = true;
    el("sendbtn").disabled = true;
  } finally {
    clearTimeout(timer);
    setTimeout(poll, POLL_MS);
  }
}
poll();
