# Rencana Pengujian, Verifikasi & Kalibrasi — Swerve TR

**Status**: spesifikasi target repo implementasi baru; bukan bukti fitur sudah tersedia atau teruji. [Router/GSD](../AGENTS.md) menentukan workflow; [pemilik kontrak](DEV_SETUP.md#document-ownership) menentukan detail yang dibaca sesuai tugas. Semua placeholder fisik tetap **BELUM TERVERIFIKASI** sampai ada hasil ukur.

Dokumen ini menetapkan standar *Definition of Done* (DoD) yang terukur, prosedur kalibrasi baku, serta langkah verifikasi perangkat lunak bagi pengembang dan *coding agents* pada **Transporter Robot (TR)** berbasis **swerve 3 roda** (ROS 2 + micro-ROS).

Setiap fitur baru **belum dianggap selesai** sebelum lulus tahapan pengujian yang relevan dan hasil ukurnya dicatat.

---

<a id="evidence-gates"></a>
## 0. Bukti verifikasi dalam workflow GSD

Gunakan `robotics-testing` untuk strategi/skenario dan `test-driven-development` untuk perubahan perilaku; implementasi mengikuti GSD plan/execute/verify. Perintah/environment build dimiliki [DEV_SETUP](DEV_SETUP.md), bukan diduplikasi sebagai tutorial di sini. Gate docs-only: link/path/anchor, status target/aktual, preservasi seluruh guardrail dan ID tiket; firmware build/flash tidak diperlukan untuk perubahan dokumentasi saja.

Setiap tiket mencatat: ID tiket + plan GSD jika tersedia, source/version yang diuji, working directory/container, perintah, exit code, hasil/artefak ukur, alat/kalibrasi dan operator uji fisik bila relevan. Bedakan **spesifikasi → implementasi → software verified → physically verified**. Source/env/perangkat yang belum tersedia adalah **BLOCKED**, bukan PASS. N/A hanya untuk gate yang memang tidak relevan disertai alasan; jangan menutup acceptance criteria fisik dengan unit test.

Sebelum flash/program/upload: izin tindakan eksplisit, board/modul dan port teridentifikasi, roda terangkat, E-Stop dalam jangkauan. Sebelum aktuasi gripper, amankan zona jepit dan beban. Tidak ada upload otomatis oleh GSD/skill/hook. Keputusan terbuka [FSM](STATE_MACHINE_AND_FMEA.md#safety-decisions) dan [ICD](ICD_AND_PROTOCOLS.md#protocol-decisions) harus selesai sebelum gate terkait dapat dinyatakan lulus.

Tambahkan negative/fault tests pada kontrak terkait: paket terpotong/oversize/inter-byte timeout/CRC rusak/tuning; interrupt/snapshot dan timer rollover; Mustika chord/Retry/objek fisik; stale command/manual override; mirror involution dan proyeksi footprint semua profil; sensor opsional hilang. Jangan mengasumsikan test tersedia sebelum environment native/bootstrap dibuat dalam scope yang disetujui.

## 1. Prinsip Keselamatan & Pengujian Bertahap

Setiap perubahan firmware (`master/` atau `slave/`) maupun konfigurasi navigasi ROS 2 wajib melewati empat gerbang pengujian secara berurutan:

1. **Gerbang 1 — Uji Logika di PC (*Host / Native Test*)**: Pengujian matematika kinematika, parser protokol, dan transisi *state machine* tanpa menyalakan motor.
2. **Gerbang 2 — Uji Meja (*Bench Test*, Roda Terangkat)**: Seluruh roda wajib terangkat bebas dari lantai dan pemutus daya fisik (E-Stop) berada dalam jangkauan tangan sebelum menyalakan aktuator.
3. **Gerbang 3 — Uji Lantai Datar (Tanpa Beban $\rightarrow$ Beban Penuh)**: Pengujian jalan lurus, menyamping, rotasi, odometri, dan gripper dengan beban realistis (3 Earth Block $\approx 1.8\text{--}2.2\text{ kg}$).
4. **Gerbang 4 — Uji Lapangan & Ketahanan (*Stress Test*)**: Uji di Ramp ($3500\text{ mm} \times 1000\text{ mm}$, tinggi $600\text{ mm}$), Transfer Area, gangguan RF/USB, dan simulasi match $180\text{ detik}$.

---

## 2. Pengujian Unit & Integrasi Software (PC / Native)

Sebelum kode diunggah ke Teensy atau STM32, *coding agent* wajib memverifikasi logika inti berikut:

| Komponen Uji | Skenario Pengujian | Kriteria Lulus |
| :--- | :--- | :--- |
| **Kinematika 3 Roda (REP-103)** | Uji *round-trip* (*inverse kinematics* lalu *forward kinematics*) pada berbagai kombinasi $(v_x, v_y, \omega_z)$: maju, mundur, *strafe* kiri/kanan, diagonal, putar CCW/CW, dan gabungan. | Hasil *forward kinematics* kembali ke input awal dengan galat numerik $< 10^{-4}$, dan tanda rotasi CCW sesuai REP-103. |
| **Optimasi Sudut $180^\circ$** | Berikan perubahan arah mendadak $> 90^\circ$ (misal maju ke mundur langsung) dan periksa sudut target serta tanda kecepatan. | Selisih putar sudut steering selalu $\le 90^\circ$ dan kecepatan drive dibalik tandanya secara konsisten. |
| **Parser biner tunggal (`shared/`)** | Kirim satu frame `0xAA` v1 valid, prefix noise, `0xBB`, baris teks, frame CRC rusak, versi 2 dengan CRC valid dan dengan CRC rusak, panjang deklarasi 65, alamat invalid, dan frame 79 byte. | Frame valid diterima; noise dihitung per byte; CRC rusak menghasilkan `kBadCrc` tanpa balasan dan tanpa perubahan state; versi 2 + CRC valid menghasilkan tepat satu `Nack(kVersion)`; panjang 65 ditolak segera. Target CTest: `tr_stream_parser_test`, `tr_protocol_test`. |
| **Fault injection bench** | Sepuluh kasus bernama: drop, crc_flip, truncate, split, duplicate, reorder, ttl_delay, noise_burst, baud_mismatch, oversize. | Setiap kasus adalah target `tr_fault_<case>` sendiri dengan hasil yang terdokumentasi; snapshot aktuator byte-identik saat frame ditolak. |
| **Watchdog, TTL, sequence** | 119 ms vs 120 ms; TTL 1/50/65535 pada batas; duplikat dan urutan lama; latch `enable` + `clear-fault`. | Target CTest: `tr_command_gate_test`; drive nol dan steering ditahan pada trip; TTL tidak mengunci latch. |
| **FSM Gripper & Interlock** | Simulasikan urutan ambil 4 blok berturut-turut, ambil Mustika saat `block_count > 0`, ambil blok saat `has_mustika = true`, rilis Mustika tanpa tahan tombol, dan sinyal Retry. | Blok ke-4 ditolak; Mustika dan blok saling mengunci (*mutex*); Retry mempertahankan `block_count` tetapi mereset `has_mustika = false`. |
| **Pencerminan Sisi Red / Blue** | Uji konversi seluruh koordinat waypoint dan batas pagar virtual Transfer Area dari sisi Merah ke Biru ($x' = 11000 - x$, $\theta' = 180^\circ - \theta$). | Seluruh waypoint sisi Biru simetris terhadap garis tengah $x = 5500\text{ mm}$ dan pagar virtual bergeser ke $x \ge 8500\text{ mm}$. |

---

## 3. SOP Kalibrasi Swerve 3 Roda

Kalibrasi wajib diulang setiap kali ada pembongkaran modul roda, penggantian ban, atau perubahan posisi sensor magnetik.

### 3.1 Verifikasi Urutan Modul & Tanda Arah (Roda Terangkat)
1. Hubungkan laptop via `tuning-bridge/` dan buka `tools/pid-tuner/swerve-pid-tuner.html` (Chrome/Chromium).
2. Pilih `MOD 1`, `MOD 2`, lalu `MOD 3` satu per satu; pastikan modul fisik yang bergerak cocok dengan stiker di rangka (`Serial5`, `Serial4`, `Serial3`).
3. Uji arah positif steering: perintah sudut bertambah positif harus memutar poros roda berlawanan jarum jam (**CCW**) dilihat dari atas. Jika terbalik, ubah konstanta tanda di konfigurasi modul.
4. Uji arah positif drive: saat roda menunjuk lurus ke $+x$ (depan), perintah kecepatan positif harus mendorong robot ke depan. Pastikan pembacaan tick encoder drive juga bertambah positif pada arah tersebut.

### 3.2 Kalibrasi Titik Nol AS5600 (`STEER_ZERO_DEG`)
1. Letakkan mistar lurus sejajar sumbu $+x$ sasis pada masing-masing modul roda, lalu sejajarkan arah roda lurus sempurna ke depan ($0^\circ$).
2. Baca sudut mentah AS5600 dari telemetri tiap modul dan simpan nilainya sebagai `STEER_ZERO_DEG` untuk masing-masing modul (Modul 1, 2, dan 3 memiliki nilai offset sendiri).
3. Putar roda secara manual ke berbagai sudut, matikan daya, lalu nyalakan kembali: pada mode AS5600 atau Hybrid, robot harus langsung mengetahui sudut fisik roda dengan error $\le 1^\circ$ tanpa perlu homing putar.

### 3.3 Kalibrasi Diameter Roda Efektif & Geometri
1. **Kalibrasi Encoder Drive**: Posisikan ketiga roda lurus pada $0^\circ$ (motor *disable*), dorong robot lurus sejauh tepat $3.000\text{ m}$ di lantai latihan menggunakan meteran.
2. Catat rata-rata perubahan tick kumulatif dari ketiga modul ($\Delta T$), lalu hitung keliling efektif dan diameter roda efektif ($D_{\text{wheel}}$) berdasarkan `DRIVE_TICKS_PER_REV`.
3. Ukur ulang koordinat pusat ban tiap modul $(r_{ix}, r_{iy})$ terhadap pusat rotasi robot untuk meminimalkan *drift* sudut pada odometri.

---

## 4. Kriteria Lulus Tuning PID (`slave/`)

Tuning dilakukan satu modul dalam satu waktu memakai Web Serial PID Tuner (`tuning-bridge/` + `swerve-pid-tuner.html`), lalu wajib diulang validasinya saat robot menapak di lantai dengan beban penuh.

### 4.1 Loop Posisi Steering ($500\text{ Hz}$)
* **Uji Step**: Berikan langkah $10^\circ$, $45^\circ$, dan $90^\circ$ (roda terangkat lalu di lantai).
* **Target Metrik Awal**:
  * *Overshoot* $< 5\%$ (ideal $< 2^\circ$).
  * *Settling time* $< 200\text{ ms}$ untuk langkah $90^\circ$.
  * *Steady-state error* $\le 1.5^\circ$.
  * **Bebas *hunting***: Tidak ada osilasi PWM bolak-balik cepat saat diam di target.

### 4.2 Loop Kecepatan Drive ($100\text{ Hz}$, Feedforward + PI)
* **Langkah Awal**: Ukur kurva PWM terhadap kecepatan terukur ($\text{rps}$) pada beberapa titik saat robot di lantai untuk mendapatkan konstanta *feedforward* ($K_f$), baru tambahkan $K_p$ dan $K_i$ kecil.
* **Uji Step**: Berikan langkah kecepatan rendah, menengah, dan tinggi, serta uji beban membawa 3 Earth Block ($\approx 2.2\text{ kg}$).
* **Target Metrik Awal**:
  * Kecepatan aktual mengikuti target dengan *steady-state error* $< 5\%$.
  * Transisi dari kecepatan tinggi ke $0$ berhenti mulus tanpa memantul ke arah berlawanan.
  * Selisih respons ketiga modul tidak menyebabkan robot berbelok saat diberi perintah lurus.

---

## 5. Pengujian Odometri, EKF & Koneksi ROS 2 / micro-ROS

Seluruh pengujian di bawah ini direkam menggunakan `rosbag2` (saat laptop tersambung) atau SD card logger Teensy untuk evaluasi angka *drift*:

| Nama Uji | Prosedur Pengujian | Metrik yang Dicatat & Target |
| :--- | :--- | :--- |
| **Uji Garis Lurus $3\text{ m}$** | Jalankan robot lurus maju $3\text{ m}$ di lantai datar (uji manual *heading hold* dan uji `/cmd_vel`). | Penyimpangan lateral (sumbu $y$) dan selisih jarak odometri vs meteran (target awal galat jarak $< 3\%$). |
| **Uji Putar di Tempat $360^\circ$** | Putar robot di tempat $1$ hingga $3$ putaran penuh, bandingkan sudut fisik, IMU, dan `/odometry/filtered`. | Perbedaan *heading* akhir vs awal (target $< 3^\circ$ per putaran) dan pergeseran posisi pusat robot minimal. |
| **Uji Persegi $1 \times 1\text{ m}$** | Gerakkan robot membentuk lintasan persegi $1\text{ m} \times 1\text{ m}$ (maju, *strafe* kiri, mundur, *strafe* kanan tanpa rotasi) kembali ke titik awal. | Besar *drift* akhir $(\Delta x, \Delta y, \Delta \theta)$ di RViz2 dan identifikasi sumber dominan (slip, diameter roda, atau offset steering). |
| **Uji Kemandirian USB (Standalone)** | Jalankan robot dengan joystick saat terhubung ke `micro_ros_agent`, lalu **cabut kabel USB laptop di tengah jalan** dan pasang kembali. | Saat dikendalikan joystick lokal: robot tidak boleh tersendat, berhenti mendadak, atau restart karena USB dicabut; micro-ROS reconnect otomatis. Uji terpisah saat ROS mengendalikan gerak: perintah ROS kedaluwarsa/dibatalkan aman, tanpa menghambat pengambilalihan manual. |
| **Uji Instant Manual Override** | Jalankan `/cmd_vel` atau Nav2 di ROS 2, lalu gerakkan stick joystick keluar *deadzone*. | Dalam $< 50\text{ ms}$, `/tr/joy_override` menjadi `true`, makro/Nav2 batal, dan kendali penuh pindah ke operator. |

---

## 6. Pengujian Gripper Solenoid/Pneumatik & Interlock

1. **Uji Keandalan Mekanisme ($20\text{ Siklus}$)**: Lakukan $20$ kali berturut-turut siklus ambil 3 Earth Block $\rightarrow$ angkat ke `CARRYING_LOCKED` $\rightarrow$ jalankan robot $2\text{ m}$ $\rightarrow$ lepas. Catat rasio keberhasilan dan sesuaikan timer pneumatik (`t_prep`, `t_grip`, `t_lift`) agar bebas gagal jepit.
2. **Uji Grid Sky Block ($5 \times 5$)**: Uji pengambilan Sky Block pada sel luar dan sel dalam tanpa menyenggol blok tetangga keluar dari posisinya (kepatuhan Rule 6.3).
3. **Uji Interlock Aturan**:
   * Coba tekan tombol ambil saat sudah memegang 3 blok $\rightarrow$ wajib ditolak + buzzer *reject*.
   * Coba ambil Mustika saat masih memegang blok $\rightarrow$ wajib ditolak.
   * Uji rilis Mustika dengan ketukan tombol singkat $\rightarrow$ wajib tidak melepas; baru melepas saat tombol ditahan sesuai durasi konfirmasi.
4. **Uji Safe State E-Stop & Retry**: Tekan tombol E-Stop fisik saat memegang 3 Earth Block. Pastikan blok tidak terjatuh, tidak ada lonjakan gerak saat E-Stop ditarik kembali sebelum tombol *Re-Arm* ditekan, dan status blok tetap tersimpan pada mode Retry.

---

## 7. Pengujian Lapangan, Ramp & Simulasi Match 180 Detik

Lapangan latihan minimal wajib mencakup **Ramp ($3500\text{ mm} \times 1000\text{ mm}$, tinggi $600\text{ mm}$)**, **Transfer Area ($1000\text{ mm} \times 1000\text{ mm}$)**, dan batas **Storage Area** sesuai Appendix V1.1:

* **Uji Ramp 10 Kali Berturut-turut**: Naik dari kaki ramp ke Transfer Area membawa 3 Earth Block, lepas blok, lalu mundur lurus tanpa berputar. Verifikasi *heading hold* menjaga robot tetap di tengah ramp tanpa mendekati tepi.
* **Uji Pagar Virtual Transfer Area**: Coba dorong stick ke arah Level 1 ($+x$ sisi Merah) saat berada di Transfer Area. Proyeksi terluar robot wajib tertahan sebelum garis $x = 2500\text{ mm}$.
* **Uji Putus Sinyal di Ramp**: Matikan joystick saat robot berada di tengah tanjakan Ramp. Pastikan `FAILSAFE_STOP` mengaktifkan pengereman aktif sehingga robot tidak meluncur mundur.
* **Simulasi Match 180 Detik**: Jalankan siklus penuh (rasio 2 E-Trip : 1 S-Trip + 1 Mustika Trip) bersama BR atau tiruan BR. Evaluasi log SD card / `rosbag2` untuk menemukan state dengan durasi terlama dan memangkas *bottleneck* waktu.

---

## 8. Checklist Verifikasi Software Pra-Match (Pit & Setup 1 Menit)

Lakukan secara berurutan sebelum masuk lapangan dan selama waktu setup $1\text{ menit}$:
1. **Di Pit (Sebelum Masuk Arena)**:
   * Pastikan Teensy ter-flash firmware **`master/`** (bukan `tuning-bridge/`).
   * Verifikasi baterai dan tekanan angin tangki pneumatik penuh, serta SD card terpasang untuk logging.
   * Uji cepat semua 3 modul swerve (roda terangkat), cek status AS5600/homing, tes 1 siklus katup solenoid, dan tes tombol E-Stop fisik + *Re-Arm*.
   * Pilih sisi tim (`RED` atau `BLUE`) pada konfigurasi pra-match.
2. **Di Lapangan (Waktu Setup 1 Menit)**:
   * Letakkan TR di dalam Start/Retry Zone ($700 \times 700 \times 700\text{ mm}$) dan pastikan tidak ada mekanisme keluar proyeksi vertikal.
   * Pastikan laptop/kabel setup telah dilepas sepenuhnya dari lapangan sebelum peluit mulai (Rule 11.8).
   * Tekan *Reset Yaw Zero* dan konfirmasi LED status menunjukkan `IDLE_READY` (hijau stabil), `block_count = 0`, dan `homing_ok = true`.