# Architecture Decision Records (ADR) — Swerve TR

**Status**: spesifikasi target repo implementasi baru; bukan bukti fitur sudah tersedia atau teruji. [Router/GSD](../AGENTS.md) menentukan workflow; [pemilik kontrak](DEV_SETUP.md#document-ownership) menentukan detail yang dibaca sesuai tugas. Semua placeholder fisik tetap **BELUM TERVERIFIKASI** sampai ada hasil ukur.

Dokumen ini mencatat **alasan teknis di balik setiap keputusan arsitektur utama** pada perangkat lunak **Transporter Robot (TR)** swerve 3 roda.

Tujuan dokumen ini adalah menjaga konsistensi desain lintas sesi pengembangan: *coding agents* **dilarang membatalkan atau merombak keputusan berstatus `LOCKED`** di bawah ini tanpa persetujuan eksplisit dari pemilik proyek.

---

**Governance**: workflow development menggunakan [GSD Core dan mapping lokal](DEV_SETUP.md#workflow-gsd); ini tidak mengganti atau membuka ulang ADR LOCKED. Dokumen pemilik kontrak: [DEV_SETUP](DEV_SETUP.md#document-ownership). Keputusan wire yang belum lengkap berada di [ICD](ICD_AND_PROTOCOLS.md#protocol-decisions); asumsi fisik/safety yang belum terbukti berada di [FSM/FMEA](STATE_MACHINE_AND_FMEA.md#safety-decisions). Label terbuka tidak memberi izin agent memilih nilai atau merombak arsitektur.

## ADR-001: Arsitektur *Standalone-First & SBC-Ready* (Teensy Mandiri, ROS 2 di Laptop)
* **Status**: `LOCKED`
* **Konteks**: Saat ini belum ada Mini PC/SBC yang terpasang di robot; pengembangan ROS 2 Humble dijalankan di laptop (Arch Linux + Distrobox). Sementara itu, Rule 11.8 mewajibkan laptop dilepas dari lapangan sebelum pertandingan dimulai.
* **Keputusan**: Jalur kendali kritis (`Joystick -> Kinematika + Bantuan Drive + FSM Gripper -> UART 3x STM32`) dijalankan $100\%$ mandiri di Teensy 4.1. ROS 2 + micro-ROS berfungsi sebagai lapisan pengembangan, visualisasi, fusi sensor EKF, dan navigasi tinggi yang siap dipindahkan 1:1 ke SBC onboard apabila suatu saat dipasang.
* **Alasan**: Mencegah risiko robot tidak bisa bertanding jika SBC belum tersedia, mengalami kegagalan *boot*, atau koneksi serial micro-ROS terputus.
* **Konsekuensi bagi Agent**: Firmware `master/` tidak boleh pernah memblokir loop utama saat menunggu `micro_ros_agent`, dan semua fitur pengaman dasar wajib hidup di Teensy.

---

## ADR-002: Penggerak Swerve 3 Roda Holonomik & Standar Koordinat REP-103
* **Status**: `LOCKED`
* **Konteks**: Robot fisik menggunakan 3 modul swerve independen. Di prototipe awal terdapat duplikasi kelas kinematika (`Kinematic` vs `Kinematic3`) dan ketidakkonsistenan tanda rotasi.
* **Keputusan**: Seluruh basis kode (`master/`, `slave/`, dan paket ROS 2) dikunci pada satu implementasi kinematika 3 roda mengikuti standar **REP-103** ($+x$ maju, $+y$ kiri, $+z$ atas, $+\omega_z$ CCW), lengkap dengan optimasi sudut $180^\circ$, *cosine velocity scaling*, dan desaturasi kecepatan.
* **Alasan**: Menghindari konflik tanda antara joystick, odometri roda, IMU, dan Nav2; sekaligus memaksimalkan keunggulan swerve untuk masuk dan mundur keluar Transfer Area ($1000 \times 1000\text{ mm}$) tanpa perlu memutar badan robot.
* **Konsekuensi bagi Agent**: Koreksi arah motor/encoder fisik tidak boleh dilakukan dengan mengubah rumus kinematika, melainkan melalui faktor tanda per modul pada file konfigurasi.

---

## ADR-003: Strategi Sensor Steering Hybrid (AS5600 + Encoder Kuadratur)
* **Status**: `LOCKED` *(dengan Opsi Fallback AS5600 Murni)*
* **Konteks**: Robot sedang bermigrasi dari encoder kuadratur $320\text{ ticks/rev}$ + homing reed switch ke sensor magnetik absolut AS5600. Bus I2C rentan terhadap *noise* EMI motor DC, sementara encoder kuadratur membutuhkan proses homing putar saat start.
* **Keputusan**: Firmware `slave/` dirancang mendukung mode **Hybrid** (AS5600 pada `I2C2` `PB10`/`PB11` untuk penetapan nol absolut instan saat *boot* + koreksi *drift* saat diam, sedangkan loop PID $500\text{ Hz}$ membaca encoder kuadratur cepat) serta opsi kompilasi **AS5600 Murni** lengkap dengan *I2C timeout/recovery*.
* **Alasan**: Menggabungkan kelebihan keduanya—zeroing instan tanpa memutar roda saat start/restart di tengah match, sekaligus kestabilan dan ketahanan *noise* tinggi pada loop PID $500\text{ Hz}$.
* **Konsekuensi bagi Agent**: Pin `PB6`/`PB7` tetap dikunci untuk `Serial1` (UART), sehingga AS5600 wajib dialokasikan ke `I2C2` (`PB10`/`PB11`) dan seluruh definisi pin solenoid lama di `slave/` dibersihkan.

---

## ADR-004: Satu Framing Biner pada Tautan UART Master $\leftrightarrow$ Slave & Transisi Bertahap Drive Closed-Loop
* **Status**: `LOCKED`
* **Konteks**: Encoder roda drive saat ini sedang dalam proses pemasangan, sedangkan steering sudah menggunakan PID penuh. Tautan master $\leftrightarrow$ slave harus punya satu kontrak wire yang tidak ambigu sebelum firmware, bench, dan golden vector dibangun di atasnya.
* **Keputusan**:
  1. Tautan slave hanya memiliki **satu** framing: frame biner `0xAA` versi 1, header 13 byte, payload 0–64 byte, trailer CRC-16/CCITT-FALSE. Tidak ada framing kedua, tidak ada CRC kedua, dan tidak ada parser teks.
  2. Mode tuning/calibration adalah perilaku slave di belakang wire SI yang sama (`kParameterGet`/`kParameterSet`/`kParameterValue` + `kAck`/`kNack` + `kDiagnostic`); tidak ada protokol teks terpisah.
  3. Drive operasi normal tetap *open-loop* PWM sampai kalibrasi encoder drive tervalidasi di lantai; transisi ke kontrol kecepatan SI memakai frame `kModuleCommand`/`kModuleFeedback` yang sama, tanpa format baru.
* **Alasan**: Menjaga robot tetap bisa dikendarai di setiap tahap tanpa membuka dua jalur parser yang bisa saling salah-tafsir, dan menghilangkan kebutuhan bongkar-pasang kabel saat tuning karena tuning tetap lewat codec yang sama.
* **Konsekuensi bagi Agent**: Dilarang menambahkan framing atau CRC kedua. Jangan mengaktifkan perintah kecepatan fisik *closed-loop* di operasi normal `master/` sebelum sesi tuning lantai selesai.
* **Catatan amandemen**: Klausa *hybrid parser* lama (biner `0xAA` + baris teks ASCII, feedback `0xBB` + CRC-8, stale 50 ms) digantikan atas otorisasi pemilik pada 2026-11-27; rujukan keputusan D-01/D-02 di `.planning/phases/01-binary-protocol-and-bench-link/01-CONTEXT.md`. Nilai watchdog yang berlaku adalah `protocol.command_timeout_ms` (120 ms) dan `protocol.feedback_timeout_ms` (150 ms) dari `config/robot.yaml`, bukan 50 ms.

---

## ADR-005: Kendali Gripper Solenoid/Pneumatik Langsung di Teensy `master/` via FSM Non-Blocking
* **Status**: `LOCKED`
* **Konteks**: Mekanisme gripper/lift direncanakan menggunakan aktuator solenoid/pneumatik dan dikendalikan langsung oleh Teensy `master/` tanpa mikrokontroler tambahan.
* **Keputusan**: Seluruh pengendalian katup solenoid diimplementasikan sebagai *Finite State Machine* (FSM) **non-blocking** berbasis timer (`millis()`/`micros()`) dan konfirmasi sensor pada Teensy `master/`, diekspos ke ROS 2 lewat `/tr/gripper/cmd` dan `/tr/gripper/state`.
* **Alasan**: Mengurangi kompleksitas komunikasi antar-board, menjamin respons instan saat dikendalikan manual tanpa ROS 2, serta memastikan jeda gerak silinder pneumatik tidak pernah memblokir loop swerve $100\text{--}200\text{ Hz}$.
* **Konsekuensi bagi Agent**: Penggunaan `delay()` di dalam fungsi gripper dilarang keras; konfigurasi *safe state* katup (tipe *double solenoid* vs *single solenoid spring-return*) wajib dimodelkan secara eksplisit.

---

## ADR-006: Prioritas Mutlak Joystick USB Host Teensy & *Instant Manual Override*
* **Status**: `LOCKED`
* **Konteks**: TR adalah robot semi-otomatis yang bertanding di arena dinamis bersama robot lawan dan harus aman saat menanjak Ramp tanpa pagar samping.
* **Keputusan**: Joystick yang terhubung lewat dongle ke USB Host Teensy (`USBHost_t36`) menjadi jalur kendali dengan prioritas tertinggi di atas seluruh perintah `/cmd_vel` dari ROS 2. Gerakan stick keluar *deadzone* langsung mengambil kendali roda dan menerbitkan `/tr/joy_override = true` untuk membatalkan Nav2/makro.
* **Alasan**: Menjamin latensi pengambilalihan paling rendah oleh operator ketika terjadi anomali navigasi atau risiko benturan di area bersama.
* **Konsekuensi bagi Agent**: Jangan memindahkan kontroler utama sepenuhnya ke node `joy_node` di PC/ROS 2 selama Teensy memegang jalur kritis.

---

## ADR-007: Penegakan Interlock Aturan Robocon 2027 di Level Firmware
* **Status**: `LOCKED`
* **Konteks**: Rulebook V1.1 menetapkan sanksi berat (*Failure* / *Forced Retry* / Diskualifikasi) untuk pelanggaran batas bawa ($3$ blok), mencampur Mustika dengan blok, blok menyentuh lantai, menjatuhkan Mustika saat serah-terima, melanggar batas Level 1, dan berkomunikasi dengan BR.
* **Keputusan**: Seluruh interlock kritis (penghitung batas 3 blok, *mutex* Mustika, kunci posisi bawa aman *Zero-Floor-Touch*, konfirmasi tahan tombol untuk *direct handover* Mustika, pagar virtual Transfer Area, dan pembacaan E-Stop fisik) wajib ditegakkan langsung di firmware Teensy—bukan hanya di node ROS 2.
* **Alasan**: Melindungi tim dari pelanggaran aturan akibat kepanikan operator atau gangguan koneksi ke host ROS 2.
* **Konsekuensi bagi Agent**: Dilarang menambahkan jalur komunikasi apa pun antara TR dan BR (Rule 11.11), dan dilarang mengganti pemutus daya E-Stop fisik dengan *software stop* semata (Rule 12.2).

---

## ADR-008: Desain Sensor Navigasi Modular (*Pluggable*) & Kepemilikan Tunggal TF
* **Status**: `LOCKED`
* **Konteks**: Ketersediaan sensor tambahan seperti array ToF atau 2D LiDAR masih dalam tahap perencanaan dan belum pasti. Selain itu, konflik penerbitan transformasi `odom -> base_footprint` adalah penyebab umum kegagalan EKF di ROS 2.
* **Keputusan**:
  1. Lokalisasi inti dikunci hanya membutuhkan **Odometri Swerve 3 Roda (`/wheel/odom`) + IMU `BNO055` (`/imu/data`)** melalui EKF 2D (`robot_localization`). Dukungan ToF (*wall-follow* / relokalisasi dinding L1) dan 2D LiDAR dirancang sebagai modul opsional yang bisa diaktifkan lewat parameter.
  2. Hanya `ekf_filter_node` yang boleh menerbitkan transformasi `odom -> base_footprint`; Teensy `swerve_base` dilarang menerbitkan TF tersebut.
* **Alasan**: Memastikan sistem navigasi dapat dibangun dan diuji sekarang tanpa menunggu pengadaan sensor tambahan, sekaligus tetap bersih untuk ekspansi.
* **Konsekuensi bagi Agent**: Node navigasi tidak boleh gagal dijalankan apabila topik ToF atau `/scan` LiDAR tidak tersedia.

---

## ADR-009: Strategi Logistik 2 E-Trip : 1 S-Trip & Transfer Area Tanpa Berputar
* **Status**: `LOCKED`
* **Konteks**: Berdasarkan Appendix V1.1, jarak E-Trip (Storage $\rightarrow$ Transfer Area) sekitar $7\text{ m}$, sedangkan S-Trip (Transfer Area $\rightarrow$ Grid Sky Block via Koridor Barat) sekitar $16\text{ m}$. Satu Complete Tower membutuhkan 2 Earth Block + 1 Sky Block, sementara TR boleh membawa hingga 3 blok sekaligus dan menaruh blok di lantai Transfer Area (Rule 4.4.3).
* **Keputusan**: Desain makro semi-otomatis dioptimalkan untuk membawa 3 blok per perjalanan dengan pola **2 E-Trip berbanding 1 S-Trip** (menghasilkan bahan 3 Complete Tower), serta gerakan masuk Transfer Area lurus dari utara (ujung Ramp), lepas ke timur, lalu mundur lurus tanpa berputar.
* **Alasan**: Menghemat waktu tempuh koridor panjang di match 180 detik dan meminimalkan risiko proyeksi sudut robot melanggar garis batas Level 1 ($x = 2500\text{ mm}$ sisi Merah) saat bermanuver di ruang sempit $1000 \times 1000\text{ mm}$.
* **Konsekuensi bagi Agent**: Profil lintasan Nav2 MPPI Omni pada segmen Ramp dan Transfer Area wajib mengunci orientasi (*heading*) konstan tanpa manuver putar di tempat.