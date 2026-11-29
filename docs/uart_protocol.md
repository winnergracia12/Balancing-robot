# Protokol UART STM32 ↔ ESP32-C3

**Versi telemetri: 3. Versi perintah: 1.** Belum diuji dengan kedua board.
**Kedua board harus di-upload ulang** setelah versi berubah; versi berbeda ditolak.

## Sambungan

| STM32 | ESP32-C3 |
|-------|----------|
| PA9 (USART1 TX) | GPIO20 (UART1 RX) |
| PA10 (USART1 RX) | GPIO21 (UART1 TX) |
| GND | GND |

115200 baud, 8N1, level 3,3 V. Kedua kabel data diperlukan.

## Aturan umum

- Pesan berbentuk `$isi*CS\n`.
- `CS` = XOR semua karakter **di antara** `$` dan `*`, 2 digit heksadesimal huruf besar.
- Semua angka bilangan bulat berskala (tanpa titik desimal).
- Pesan dengan checksum atau format salah dibuang (termasuk log boot ROM ESP32).

## Telemetri: STM32 → ESP32 (10 Hz)

```text
$T,3,seq,state,reason,pitch,rate,kp,ki,kd,sp,out,mL,mR,rpmL,rpmR,vbat,flags,P,I,D,ackId,ackCode,potKp,potKi,potKd*CS\n
```

| # | Field | Arti | Skala / nilai |
|---|-------|------|---------------|
| 0 | `T` | Jenis pesan: telemetri | |
| 1 | `3` | Versi | |
| 2 | seq | Nomor urut (naik juga bila pesan dilewati) | uint32 |
| 3 | state | 0 DISARMED, 1 ARMED, 2 TRIPPED | |
| 4 | reason | 0 -, 1 manual, 2 jatuh, 3 IMU basi, 4 sudut tidak valid, 5 fault driver, 6 baterai | |
| 5 | pitch | Sudut pitch, positif = condong ke depan | derajat × 100 |
| 6 | rate | Laju pitch | derajat/detik × 10 |
| 7–9 | kp, ki, kd | Gain yang **sedang dipakai** | × 100, × 100, × 1000 |
| 10 | sp | Titik seimbang | derajat × 100 |
| 11 | out | Keluaran PID (dihitung) | % × 10 |
| 12–13 | mL, mR | Perintah yang benar-benar ke motor | % × 10 |
| 14–15 | rpmL, rpmR | Kecepatan roda | rpm × 10 |
| 16 | vbat | Tegangan pack; -1 = monitor dimatikan | mV |
| 17 | flags | Lihat tabel bit | |
| 18–20 | P, I, D | Sumbangan suku PID | % × 10 |
| 21 | ackId | Nomor perintah terakhir yang diproses | uint32 |
| 22 | ackCode | Hasilnya: 0 belum ada, 1 diterima, 2 di luar batas, 3 bukan mode web, 4 ditolak | |
| 23–25 | potKp, potKi, potKd | Gain menurut potensiometer | × 100, × 100, × 1000 |

| Bit (nilai) | Arti bila 1 |
|-------------|-------------|
| 1 | Data IMU layak dan baru |
| 2 | Sudut (filter) tersedia |
| 4 | Keluaran PID ke motor aktif (`BALANCE_OUTPUT_ENABLE`) |
| 8 | Gyro sudah dikalibrasi |
| 16 | Encoder siap |
| 32 | `VBAT_CUTOFF_V` sudah diisi |
| 64 | Baterai di bawah cutoff |
| 128 | Gain berasal dari web |

## Perintah: ESP32 → STM32 (hanya saat pengguna menekan tombol di web)

```text
$C,1,id,cmd,a,b,c*CS\n
```

| cmd | Fungsi | a | b | c |
|-----|--------|---|---|---|
| `S` | Pilih sumber gain | 0 = potensiometer, 1 = web | 0 | 0 |
| `G` | Isi gain web | Kp × 100 | Ki × 100 | Kd × 1000 |

**Tidak ada perintah biner lain.** Perintah teks dibahas di bagian jembatan konsol.

Aturan di STM32:

- `G` hanya diterima dalam mode web, dengan 0 ≤ nilai ≤ `PID_K*_MAX`.
- Saat berpindah ke web, gain web diawali dari gain yang sedang dipakai.
- Gain berubah bertahap (`PID_GAIN_RAMP_S`).
- Setelah reset, sumber selalu potensiometer. Nilai web tidak disimpan.
- `PID_WEB_CONTROL_ENABLE 0` menolak mode web.

Pengiriman ulang: ESP32 mengirim ulang tiap `CMD_RETRY_MS` (200 ms) sampai `ackId` cocok,
maksimal `CMD_MAX_TRIES` (5) kali. Perintah aman diterima lebih dari sekali.

## Jembatan konsol (teks)

Aktif bila `UART_CONSOLE_ENABLE 1` di STM32.

| Arah | Format | Isi |
|------|--------|-----|
| ESP32 → STM32 | `>perintah\n` | Diketik di Serial Monitor ESP32. Aturannya sama dengan USB STM32 |
| ESP32 → STM32 | `!perintah\n` | Dari terminal web. Hanya perintah dalam daftar izin |
| STM32 → ESP32 | `#teks\n` | Teks konsol, akhir baris |
| STM32 → ESP32 | `+teks\n` | Teks konsol, baris masih berlanjut |

Perintah maksimal 31 karakter (27 dari Serial Monitor ESP32 atau web).

Daftar izin web (`webCommandAllowed` di `STM32_Balancing.ino`): `HELP`, `H`, `?`,
`STATUS`, `SAFE`, `IMU`, `SCAN`, `STREAM`, `CAL`, `STATS`, `REINIT`, `ZERO`, `ENC`,
`ENCS`, `ENCZERO`, `BAT`, `UART`, `PID`, `PIDS`, `PIDSRC`, `DUTY`, `X`, `DISARM`.

Perintah motor, `ARM`, `SP`, dan `HANG` ditolak bila berasal dari web.

## Penanganan kesalahan

| Kondisi | Perilaku |
|---------|----------|
| Checksum, jumlah field, atau versi salah | Pesan dibuang, penghitung `rusak` naik |
| Tidak ada telemetri > 1 s | ESP32 menampilkan "STM32 tidak terhubung" dan menonaktifkan tombol |
| ESP32 mati / Wi-Fi putus saat mode web | STM32 **tetap memakai nilai web terakhir**. Kembali ke pot dengan perintah Serial `PIDSRC POT` atau reset |
| Buffer kirim STM32 penuh | Pesan dilewati, STM32 tidak menunggu |

## Mengubah protokol

Naikkan versi dan ubah **kedua** sisi: `STM32_Balancing/Communication.h` dan
`ESP32C3_Communication/Communication.h`.
