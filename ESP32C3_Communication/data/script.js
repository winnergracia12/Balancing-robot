// Dashboard hanya-tampil: hanya melakukan GET /data. Bentuk JSON dibuat oleh
// webSendData() di WiFiWeb.h; tiruannya ada di preview/server.js.
const POLL_MS = 200;   // selang pembaruan halaman
const STATES = [["DISARMED", ""], ["ARMED", "ok"], ["TRIPPED", "bad"]];
const REASONS = ["", "Dimatikan manual", "Jatuh (miring melebihi batas)", "Data IMU basi",
                 "Sudut tidak valid", "Fault driver", "Baterai rendah"];

const el = id => document.getElementById(id);
const set = (id, v) => { el(id).textContent = v; };
const fix = (v, n) => (v === null || v === undefined) ? "--" : v.toFixed(n);

function banner(text) {
  el("banner").style.display = text ? "block" : "none";
  set("banner", text);
  el("root").classList.toggle("stale", !!text);
}

function render(d) {
  if (!d.have) {
    banner("Belum ada data dari STM32. Cek kabel PA9 ke GPIO20 dan GND.");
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

  const note = el("batnote");
  if (d.vbat === null)   { note.textContent = "Baterai tidak terbaca."; note.className = "k"; }
  else if (f & 64)       { note.textContent = "BATERAI RENDAH"; note.className = "k bad"; }
  else if (!(f & 32))    { note.textContent = "Proteksi baterai belum diatur (cutoff kosong)."; note.className = "k warn"; }
  else                   { note.textContent = ""; note.className = "k"; }

  set("foot", "IMU " + ((f & 1) ? "OK" : "BERMASALAH") +
      " · gyro " + ((f & 8) ? "terkalibrasi" : "belum dikalibrasi") +
      " · pesan #" + d.seq + " · rusak " + d.bad);
}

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
  } finally {
    clearTimeout(timer);
    setTimeout(poll, POLL_MS);
  }
}
poll();
