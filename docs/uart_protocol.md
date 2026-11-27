# Protokol UART STM32 → ESP32-C3

**Status:** versi 2, kode compile, **belum diuji dengan kedua board**.
Versi 2 menambah suku P, I, D (field 18–20). **Kedua board harus di-upload ulang**; versi
yang berbeda ditolak sebagai pesan rusak.

## Sambungan

| STM32 | ESP32-C3 |
|-------|----------|
| PA9 (USART1 TX) | GPIO20 (UART1 RX) |
| PA10 (USART1 RX) | GPIO21 (UART1 TX) |
| GND | GND |

115200 baud, 8N1, level 3,3 V.

## Arah

**Satu arah: STM32 → ESP32.** Tidak ada perintah ke STM32. Byte apa pun yang diterima
STM32 (termasuk log boot ROM ESP32 di GPIO21) dibaca lalu dibuang. Web dashboard tidak
bisa ARM, DISARM, atau mengubah PID.

## Format pesan

```text
$T,2,seq,state,reason,pitch,rate,kp,ki,kd,sp,out,mL,mR,rpmL,rpmR,vbat,flags,P,I,D*CS\n
```

- Semua angka bilangan bulat berskala (tanpa titik desimal).
- `CS` = XOR semua karakter **di antara** `$` dan `*`, ditulis 2 digit heksadesimal.
- Laju 10 pesan per detik (`ESP_TELEMETRY_PERIOD_MS`).
- Panjang sekitar 80–130 byte; pada 10 Hz memakai sekitar 7–11% kapasitas 115200 baud.

| # | Field | Arti | Skala / nilai |
|---|-------|------|---------------|
| 0 | `T` | Jenis pesan: telemetri | |
| 1 | `2` | Versi protokol | |
| 2 | seq | Nomor urut (naik juga bila pesan dilewati) | uint32 |
| 3 | state | 0 DISARMED, 1 ARMED, 2 TRIPPED | |
| 4 | reason | 0 -, 1 manual, 2 jatuh, 3 IMU basi, 4 sudut tidak valid, 5 fault driver, 6 baterai | |
| 5 | pitch | Sudut pitch, positif = condong ke depan | derajat × 100 |
| 6 | rate | Laju pitch | derajat/detik × 10 |
| 7 | kp | Gain dari potensiometer | × 100 |
| 8 | ki | | × 100 |
| 9 | kd | | × 1000 |
| 10 | sp | Titik seimbang | derajat × 100 |
| 11 | out | Keluaran PID (dihitung) | % × 10 |
| 12 | mL | Perintah yang benar-benar ke motor kiri | % × 10 |
| 13 | mR | Motor kanan | % × 10 |
| 14 | rpmL | Kecepatan roda kiri | rpm × 10 |
| 15 | rpmR | Roda kanan | rpm × 10 |
| 16 | vbat | Tegangan pack; -1 = monitor dimatikan | mV |
| 17 | flags | Lihat tabel bit | |
| 18 | P | Sumbangan suku proporsional | % × 10 |
| 19 | I | Sumbangan suku integral | % × 10 |
| 20 | D | Sumbangan suku turunan | % × 10 |

| Bit (nilai) | Arti bila 1 |
|-------------|-------------|
| 1 | Data IMU layak dan baru |
| 2 | Sudut (filter) tersedia |
| 4 | Keluaran PID ke motor aktif (`BALANCE_OUTPUT_ENABLE`) |
| 8 | Gyro sudah dikalibrasi |
| 16 | Encoder siap |
| 32 | `VBAT_CUTOFF_V` sudah diisi |
| 64 | Baterai di bawah cutoff |

Contoh bentuk pesan (angka ilustrasi; `CS` tidak dihitung):

```text
$T,2,1234,0,0,-152,35,840,120,215,0,-53,0,0,0,0,7620,27,-128,0,75*CS
```

## Penanganan kesalahan

| Kondisi | Perilaku |
|---------|----------|
| Checksum, jumlah field, atau versi salah | ESP32 membuang pesan, penghitung `rusak` naik |
| Tidak ada pesan valid > 1 s | ESP32 menampilkan "STM32 tidak terhubung" (`LINK_TIMEOUT_MS`) |
| Buffer kirim STM32 penuh | Pesan dilewati, STM32 tidak menunggu (`dilewati` di perintah `UART`) |
| ESP32 mati / kabel lepas | Tidak berpengaruh pada balancing |

## Mengubah protokol

Naikkan versi (field 1) dan ubah **kedua** sisi: `STM32_Balancing/Communication.h`
dan `ESP32C3_Communication/Communication.h`.
