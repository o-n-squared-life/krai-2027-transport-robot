# AGENTS.md — Panduan Kerja Coding Agents (TR Swerve 3 Roda)

Dokumen ini adalah kontrak teknis dan titik masuk utama bagi *coding agents* yang mengembangkan perangkat lunak **Navigasi** dan **Gripper** untuk **Transporter Robot (TR)** berbasis **3-wheel Swerve Drive (semi-otomatis)** pada lomba **ABU Robocon 2027 V1.1 (*The Pursuit of Mustika Nusantara*)**.

Dokumen ini **100% berfokus pada lingkup pemrograman** dengan arsitektur **ROS 2 + micro-ROS** bergaya ***Standalone-First & SBC-Ready***.

---

## 1. Control Plane: GSD Core & Unified Routing

**Status workspace**: repo ini adalah **repo implementasi baru**; baseline audit hanya berisi [AGENTS.md](AGENTS.md) dan `docs/`, belum firmware, `ros2_ws/`, Git, atau `.planning/`. Periksa ulang kondisi aktual sebelum bertindak. `~/Programming/swerve-robot/` hanya referensi legacy, bukan target edit. Path implementasi di bawah adalah **struktur target**, bukan bukti fitur sudah tersedia.

**Workflow utama development adalah [GSD Core](https://github.com/open-gsd/gsd-core)**: discuss/spec → plan → execute → verify/review. Skills teknis mendukung workflow tersebut, bukan membuat pipeline paralel. Pemetaan entry skills, status tooling, dan saran custom skills: [DEV_SETUP](docs/DEV_SETUP.md#workflow-gsd). Backlog proyek tetap sumber urutan/acceptance criteria; plan GSD harus memetakan tiketnya.

**Resolusi konflik**: instruksi platform dan scope/izin pengguna tetap berlaku. Di antara referensi teknis, **aturan proyek di AGENTS.md dan docs/ selalu mengalahkan skill eksternal umum**. ADR `LOCKED` tidak boleh diubah sepihak. Konflik internal proyek ditandai **KEPUTUSAN DIPERLUKAN**, bukan diputuskan agent dengan mengurangi keselamatan.

| Jenis Tugas / Folder | Skill yang Wajib Dipakai (sesuai scope) | Dokumen docs/ yang Wajib Dibaca | Gate Verifikasi |
| :--- | :--- | :--- | :--- |
| Arsitektur lintas subsistem | `robotics-software-principles` | [SYSTEM](docs/SYSTEM_REFERENCE_AND_GUIDE.md), [DECISIONS](docs/DECISIONS.md) | Konsistensi ADR, struktur aktual/target, safety |
| `master/`, `slave/`, `tuning-bridge/` | custom `embedded-realtime-cpp`, `platformio-build-and-test` | [HARDWARE](docs/HARDWARE_MAPPING.md), [DEV](docs/DEV_SETUP.md), [TEST](docs/TEST_AND_CALIBRATION.md) | Build terdampak, Flash/RAM, timing/ISR; tanpa upload |
| Kinematika / odometri / joystick axes | custom `swerve-protocol-and-rep103`, `robotics-testing` | [HARDWARE](docs/HARDWARE_MAPPING.md), [SYSTEM](docs/SYSTEM_REFERENCE_AND_GUIDE.md), [TEST](docs/TEST_AND_CALIBRATION.md) | Round-trip <1e-4, tanda REP-103, optimasi sudut, build |
| UART / `protocol.h` / `tools/pid-tuner/` | custom `swerve-protocol-and-rep103`, `robotics-testing` | [ICD](docs/ICD_AND_PROTOCOLS.md), [HARDWARE](docs/HARDWARE_MAPPING.md), [DEV](docs/DEV_SETUP.md) | Golden bytes/layout, parser campuran/rusak, build endpoint; browser test bila UI berubah |
| Gripper / E-Stop / Retry | custom `embedded-realtime-cpp`, `robotics-testing` | [FSM](docs/STATE_MACHINE_AND_FMEA.md), [UX](docs/OPERATOR_UX.md), [HANDOVER](docs/HANDOVER_AND_FIELD_LOGIC.md), [HARDWARE](docs/HARDWARE_MAPPING.md) | Transisi/interlock/fault native; gate fisik terpisah |
| `drive-encoder/`, `hw-993-code/` | custom `embedded-realtime-cpp`, `platformio-build-and-test` | [HARDWARE](docs/HARDWARE_MAPPING.md), [DEV](docs/DEV_SETUP.md), [TEST](docs/TEST_AND_CALIBRATION.md) | Build manifest aktual, pin terverifikasi; tanpa upload |
| ROS 2 / micro-ROS / Distrobox | `ros2`, `ros-distrobox-development`; custom `ros2-distrobox-arch` | [ICD](docs/ICD_AND_PROTOCOLS.md), [DEV](docs/DEV_SETUP.md), [DECISIONS](docs/DECISIONS.md) | Build/test Humble dalam Distrobox, TF/QoS, reconnect/standalone |
| Debug koneksi MCU/ROS | `systematic-debugging`, `ros2-micro-ros-bringup` | [ICD](docs/ICD_AND_PROTOCOLS.md), [DEV](docs/DEV_SETUP.md), [FSM](docs/STATE_MACHINE_AND_FMEA.md) | Bukti firmware → serial → container → ROS |
| Nav2 / EKF / mission / field logic | `ros2`, `robotics-testing` | [ICD](docs/ICD_AND_PROTOCOLS.md), [HANDOVER](docs/HANDOVER_AND_FIELD_LOGIC.md), [SYSTEM](docs/SYSTEM_REFERENCE_AND_GUIDE.md), [TEST](docs/TEST_AND_CALIBRATION.md) | Omni/TF, mirror/footprint, preemption, sensor opsional |
| Dokumentasi / ADR / backlog | `gsd-docs-update`, `technical-documentation`; `omh-agent-instructions` untuk router | Dokumen pemilik kontrak + [DECISIONS](docs/DECISIONS.md) | Link/path/anchor, preservasi substansi dan guardrail; tanpa build firmware untuk docs-only |
| Flash/SWD diminta eksplisit | `embedded-arm-flashing` **atau** `stm32-swd-programming`; custom `platformio-build-and-test` | [DEV](docs/DEV_SETUP.md), [HARDWARE](docs/HARDWARE_MAPPING.md), [TEST](docs/TEST_AND_CALIBRATION.md) | Izin tindakan + board/modul teridentifikasi + roda terangkat + E-Stop; erase/unlock perlu izin tersendiri |

Selalu pilih entry GSD sesuai intent; muat hanya skills domain relevan. Bug menambahkan `systematic-debugging`, perubahan perilaku menambahkan `test-driven-development`. Custom skills ada di `~/.agents/skills/<nama>/SKILL.md` tetapi belum terdaftar di katalog Hermes baseline: baca file eksplisit jika loader tidak menemukannya, laporkan fallback; jangan menginstal/mengaktifkan diam-diam. Jangan menghapus source pengguna/legacy atas nama TDD.

Pemilik kontrak detail dan progressive disclosure: [DEV_SETUP](docs/DEV_SETUP.md#document-ownership). Baca hanya dokumen relevan dari tabel; jangan memuat seluruh inventaris skill.
---

## 2. Platform dan struktur target

**Teensy 4.1 (`master/`) + 3× STM32F103C8 (`slave/`)**; gripper solenoid/pneumatik langsung di master. Host: laptop **Arch Linux + Distrobox Ubuntu 22.04 / ROS 2 Humble**; belum SBC onboard, target migrasi 1:1. Arsitektur/stack lengkap: [SYSTEM](docs/SYSTEM_REFERENCE_AND_GUIDE.md); pin/geometri: [HARDWARE](docs/HARDWARE_MAPPING.md).

Direktori target: `master/`, `slave/`, `tuning-bridge/`, `tools/pid-tuner/`, `drive-encoder/`, `hw-993-code/`, `ros2_ws/`. Paket ROS target: `tr_interfaces`, `tr_description`, `tr_localization`, `tr_navigation`, `tr_gripper`, `tr_mission`. Repo baru belum menyediakan path implementasi tersebut pada baseline. `tuning-bridge/` hanya firmware Teensy sementara untuk tuning; wajib kembali ke master sebelum operasi normal. Detail tooling/build: [DEV](docs/DEV_SETUP.md).

## 3. Prinsip Arsitektur & Batasan Ketat (*Guardrails*)

### 3.1 Prinsip Arsitektur (*Standalone-First & SBC-Ready*)
Putus host saat manual tidak boleh menghambat joystick; saat ROS mengendalikan gerak, batalkan perintah ROS stale secara aman. [Batas interpretasi fault](docs/STATE_MACHINE_AND_FMEA.md#safety-decisions).
1. **Kemandirian Penuh Teensy**: Jalur kritis (`Joystick USB Host` $\rightarrow$ `Teensy Kinematika + Bantuan Drive + Gripper Solenoid` $\rightarrow$ `UART 3x STM32`) **wajib bekerja $100\%$ meskipun USB laptop/micro-ROS tidak terhubung atau dicabut mendadak** (Rule 11.8).
2. **Prioritas Mutlak Joystick Manual**: Input stick di luar *deadzone* pada `USBHost_t36` langsung mengalahkan `/cmd_vel` ROS 2 dan menerbitkan `/tr/joy_override = true`.
3. **Sensor Navigasi Modular (*Pluggable*)**: Lokalisasi inti hanya mengasumsikan **Odometri Swerve 3 Roda + IMU (`BNO055`)**. Sensor ToF atau 2D LiDAR bersifat opsional dan tidak boleh memblokir sistem bila belum terpasang.
4. **Aturan TF Tunggal**: Node micro-ROS `swerve_base` menerbitkan data (termasuk `/wheel/odom`, IMU dan status sesuai ICD), tetapi **dilarang** menerbitkan transformasi `odom` $\rightarrow$ `base_footprint` (milik eksklusif `ekf_filter_node`).

### 3.2 Batasan Firmware & Perangkat Keras
**REP-103**: `+x` maju, `+y` kiri, `+z` atas, `+ωz` CCW; tanda motor/encoder dikoreksi di config per modul, bukan rumus. Steering slave **500 Hz**, drive **100 Hz**. Geometri wajib hasil ukur, bukan radius contoh.
1. **Non-Blocking Real-Time**: Dilarang menggunakan `delay()`, alokasi maupun dealokasi memori dinamis di dalam loop kontrol `master/` (termasuk FSM katup solenoid) maupun `slave/`.
2. **Eksklusivitas Port USB Teensy**: `Serial` (USB Device) khusus untuk transport `micro-ROS`. Hapus atau pindahkan seluruh debug teks ke `Serial8`.
3. **Pemetaan UART ke 3 Slave**: Urutan target adalah Modul 1 pada `Serial5`, Modul 2 pada `Serial4`, dan Modul 3 pada `Serial3` (jangan diubah tanpa verifikasi fisik).
4. **Resolusi Konflik Pin STM32**: `PB6`/`PB7` terkunci untuk `Serial1` (UART). Sensor AS5600 wajib dialokasikan ke `I2C2` (`PB10`/`PB11`) dengan *I2C timeout/recovery*, dan definisi pin solenoid lama pada `slave/` wajib dibersihkan.
5. **Parser UART Hybrid**: `slave/` wajib mempertahankan pemisahan paket biner `0xAA` dari perintah teks ASCII tuning, dengan failsafe bahwa paket `0xAA` **valid** otomatis mematikan mode tuning; detail resinkronisasi mengikuti ICD.
6. **Transisi Encoder Drive**: Jangan mengaktifkan *closed-loop velocity PID* pada operasi normal sebelum verifikasi pin fisik (`PA9`/`PA10`) dan tuning lantai selesai.

### 3.3 Batasan Aturan ABU Robocon 2027 di Level Software
1. **Larangan Komunikasi TR–BR (Rule 11.11)**: Dilarang merancang komunikasi nirkabel, optik, maupun sinyal berkode apa pun antara TR dan BR.
2. **Interlock Batas Bawa (Rule 3.4.3, 3.4.6, 6.4)**: Maksimal $3$ blok; dilarang mencampur Mustika dengan blok apa pun.
3. **Interlock *Zero-Floor-Touch* (Rule 5.1.4, 6.3)**: Saat membawa blok, kunci posisi angkat aman (termasuk di tanjakan Ramp $9.7^\circ$) dan batasi kecepatan hingga posisi aman terverifikasi.
4. **Pagar Virtual Transfer Area (Rule 4.3.1, 4.3.3)**: Dihitung dari proyeksi vertikal terluar *footprint* dinamis; TR sisi Merah tertahan di $x \le 2500\text{ mm}$ (sisi Biru di $x \ge 8500\text{ mm}$).
5. **Direct Handover Mustika (Rule 3.4.5, 6.2)**: Mustika wajib diserahkan langsung ke BR **tanpa menyentuh lantai**; rilis otomatis dilarang. Pelepasan katup hanya setelah BR menopang secara visual dan operator menahan **`R1` + Aksi Kanan selama `300 ms`**.
6. **Mode Retry & E-Stop Fisik (Rule 5.3.2, 12.2)**: Retry membatalkan makro/navigasi, mempertahankan blok, dan mereset status Mustika; reset flag **bukan izin melepas objek fisik**. Pemutus daya E-Stop wajib *hardwired*; firmware membaca pin status dan mewajibkan *Re-Arm* aman.

---

## 4. Referensi legacy

Enam temuan prototipe dan target koreksinya dipertahankan lengkap di [TASK_BACKLOG](docs/TASK_BACKLOG.md#legacy-audit); baca untuk Fase 0, bukan setiap tugas.

## 5. Protokol Kerja Agent

* `.planning/` adalah state/plan/evidence GSD setelah inisialisasi yang diizinkan; `docs/` tetap kontrak teknis. Jangan membuat Git/GSD state, commit, push, tag, merge, atau menjalankan autonomous mode tanpa izin. Satu tugas berarti satu unit perubahan atomik yang siap commit, bukan izin commit otomatis.
* Laporan akhir membedakan spesifikasi, implementasi, build/test software, dan verifikasi fisik. Gate yang terhalang source/environment adalah **BLOCKED**, bukan PASS. Catat perintah, direktori/environment, exit code, hasil ukur, dan gate yang tertunda.
* Satu pemilik penulisan per file; review logic, real-time, fault, protokol, dan test secara independen bila memungkinkan. Hindari framework/interface/dependensi spekulatif dan komentar dekoratif; pertahankan alasan keselamatan.
* Docs-only: link/path/anchor dan preservasi kontrak diperiksa; tidak ada build firmware atau source implementasi dalam dokumen desain. Diagram/rumus/tabel/prosedur tetap diperbolehkan.

* Ikuti urutan [TASK_BACKLOG](docs/TASK_BACKLOG.md); satu fitur/perbaikan per unit commit yang diizinkan. Pertahankan jalur manual yang telah berfungsi, jangan klaim always-drivable tanpa uji.
* Tampilkan rencana ringkas dan *diff* sebelum memodifikasi file inti (`kinematics`, `protocol.h`, `slave/src/main.cpp`, atau modul gripper).
* Dilarang upload/flash/program otomatis. Perlu izin tindakan eksplisit, identitas board/modul, konfirmasi roda terangkat dan E-Stop fisik dalam jangkauan. Izin build tidak mencakup upload; cukup pastikan build bersih (`pio run` / `colcon build`) serta lulus uji unit, lalu berikan langkah verifikasi dengan syarat wajib **roda terangkat dari lantai** pada uji awal.