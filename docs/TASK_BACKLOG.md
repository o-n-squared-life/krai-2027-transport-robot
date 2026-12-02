# Task Backlog Eksekusi Programming — Swerve TR

Dokumen ini memecah keseluruhan rencana pengembangan **Navigasi Swerve 3 Roda** dan **Gripper Solenoid/Pneumatik** (ROS 2 + micro-ROS) menjadi daftar tugas atomik dan berurutan yang siap dieksekusi oleh *coding agents*.

**Aturan Eksekusi**:
* Kerjakan tugas **secara berurutan per fase**; jangan melompat ke fase berikutnya sebelum *Acceptance Criteria* fase saat ini terpenuhi.
* **Satu tugas = satu unit perubahan atomik** yang siap commit / pull request dan dapat dikompilasi serta diuji terpisah. Commit/push/tag/PR tetap memerlukan izin pengguna; GSD tidak memberi izin otomatis.
* Setiap tugas mempertahankan jalur manual yang telah berfungsi (*always drivable*); klaim kelulusan memerlukan bukti uji, bukan sekadar plan selesai. Bootstrap repo baru belum memiliki baseline kendali fisik.
* Workflow utama: [GSD Core](DEV_SETUP.md#workflow-gsd). Setiap plan/summary/verification memuat ID tiket dan gate pada tabel di bawah; `.planning/` bukan backlog teknis kedua. Fase berikutnya menunggu acceptance criteria fase sebelumnya; T4.4 tetap opsional bersyarat sensor fisik.

---

<a id="legacy-audit"></a>
## Baseline repo baru dan temuan legacy

Repo ini menjadi implementasi baru; path firmware/ROS di tiket adalah **target** sampai file tersedia. `~/Programming/swerve-robot/` hanya referensi legacy. Jangan menganggap enam temuan berikut sebagai source aktif repo ini atau menyalin implementasinya tanpa review:

1. **Konflik Sistem Koordinat**: `master/src/main.cpp` dan `master/lib/kinematics/kinematic.cpp` saat ini meletakkan modul depan pada sumbu $+Y$ ($+Y$ maju, $+X$ kanan), sedangkan `slave/lib/odometry/odometry.h` dan ROS 2 memakai **REP-103** ($+X$ maju, $+Y$ kiri, $+Z$ CCW). **Target**: Samakan seluruhnya ke REP-103.
2. **Duplikasi & Error Kompilasi Kinematika**: `master/lib/kinematics/kinematic.{h,cpp}` memiliki ketidakcocokan tanda tangan konstruktor/member, sementara `master/src/main.cpp` memakai kelas terpisah `Kinematic3`. **Target**: Konsolidasikan menjadi satu kelas kinematika tunggal yang lolos uji *round-trip* di PC.
3. **Ketidakcocokan Radius Robot**: `master/src/main.cpp` memakai jarak roda $0.25\text{ m}$, sedangkan `slave/config/config.h` memakai `ROBOT_RADIUS = 0.40` ($0.80\text{ m}$ diameter, melampaui batas dimensi awal $700 \times 700\text{ mm}$ pada Rule 11.5). **Target**: Gunakan hasil pengukuran fisik aktual dari `docs/HARDWARE_MAPPING.md`.
4. **Komentar vs Variabel UART Tertukar**: Pada `master/src/main.cpp`, jalur `Serial3` diberi komentar modul 2 tetapi mengirim data modul 3 (`oA3`, `oS3`), dan `Serial4` diberi komentar modul 3 tetapi mengirim data modul 2 (`oA2`, `oS2`). **Target**: Sinkronkan kode dengan tabel verifikasi fisik.
5. **Konflik & Ketidaksinkronan Konfigurasi `slave/`**: `README.md` menyebut `HAS_DRIVE_ENCODER = 0`, sedangkan `slave/config/config.h` menetapkan `1` pada `PA9`/`PA10`; selain itu terdapat sisa definisi pin solenoid (`solenoidGrip`) yang berpotensi bentrok dengan `I2C2`. **Target**: Bersihkan pin solenoid dari `slave/` dan sinkronkan dokumentasi konfigurasi.
6. **Typo pada Proyek Uji `hw-993-code/platformio.ini`**: Terdapat kesalahan ketik flag build (`-D ENABLE_HWSERIAL1zz`) dan nama port monitor (`/dev/ttyACM04`).

**Prasyarat Fase 0**: sepakati bootstrap source minimal/struktur target dalam plan GSD; manifest dan native environment belum tersedia pada baseline. Jangan menjalankan build terhadap legacy lalu melaporkannya sebagai keberhasilan repo baru. Geometri/pin bertanda belum diukur tetap **BELUM TERVERIFIKASI**; gate terkait **BLOCKED** sampai bukti tersedia.


### Legenda skill dan bukti per tiket

Semua tiket memakai entry GSD sesuai tahap pada [DEV_SETUP](DEV_SETUP.md#workflow-gsd). Kode kolom **Skills domain**: **E**=`embedded-realtime-cpp`; **P**=`platformio-build-and-test`; **C**=`swerve-protocol-and-rep103`; **D**=`ros2-distrobox-arch` (keempatnya custom, fallback baca file sesuai AGENTS); **H**=`ros2` + `ros-distrobox-development`; **R**=`robotics-testing`; **T**=`test-driven-development`; **V**=`verification-methodology`. Bug menambahkan `systematic-debugging`; debug link memakai `ros2-micro-ros-bringup`. Lookup library memakai upstream/Context7 sesuai manifest, bukan menebak API.

Gate software mengikuti [DEV_SETUP](DEV_SETUP.md); gate/angka uji normatif mengikuti [TEST](TEST_AND_CALIBRATION.md#evidence-gates). Tiap tiket harus punya status implementasi, software, fisik dan evidence terpisah. Build/alat tidak tersedia adalah **BLOCKED**, bukan PASS. Semua aksi board menunggu izin fisik; tidak ada tag/flash otomatis pada T5.3. Keputusan terbuka: [wire](ICD_AND_PROTOCOLS.md#protocol-decisions), [safety](STATE_MACHINE_AND_FMEA.md#safety-decisions).

## Fase 0: Pembersihan Fondasi & Perbaikan Bug Eksisting

*Tujuan: Menghapus seluruh kontradiksi koordinat, duplikasi kode, dan bug prototipe sebelum menambah fitur baru.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | Skills domain | Gate spesifik / dependensi |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **T0.1** | **Konsolidasi Kinematika REP-103** | `master/lib/kinematics/`, `master/src/main.cpp` | [AGENTS.md](../AGENTS.md), [HARDWARE_MAPPING.md](HARDWARE_MAPPING.md) | Hapus duplikasi `Kinematic3`; perbaiki ketidakcocokan konstruktor `Kinematic`; samakan sumbu ke REP-103 ($+X$ maju, $+Y$ kiri, $+\omega_z$ CCW); proyek `master/` kompilasi bersih (`pio run`). | E + P + C + T | Prasyarat bootstrap/native; RED/GREEN tanda/round-trip; build master; geometri belum diukur memblokir kalibrasi final. |
| **T0.2** | **Unit Test Kinematika & Optimasi $180^\circ$ (Native PC)** | `master/test/`, `master/platformio.ini` | [TEST_AND_CALIBRATION.md](TEST_AND_CALIBRATION.md) | Uji *round-trip* (inverse $\rightarrow$ forward) lulus dengan galat $< 10^{-4}$ untuk semua arah dan rotasi; uji optimasi sudut $180^\circ$ lulus pada `pio test -e native`. | P + C + R + T | Dependensi bootstrap; native round-trip <1e-4, nol/wrap/90°/180°/desaturasi; hasil test nyata. |
| **T0.3** | **Sinkronisasi Pemetaan UART & Geometri Modul** | `master/src/main.cpp`, `slave/config/config.h` | [HARDWARE_MAPPING.md](HARDWARE_MAPPING.md) | Perbaiki ketidaksinkronan komentar vs variabel `Serial3`/`Serial4`; samakan konstanta jarak modul dan diameter roda ke nilai fisik terukur; bersihkan definisi pin solenoid lama di `slave/config/config.h`; perbaiki typo pada `hw-993-code/platformio.ini`. | E + P + C | Build master/slave/hw-993 terdampak; mapping/sign diuji; hasil ukur fisik wajib, bukan radius contoh. |
| **T0.4** | **Header Protokol Bersama (`protocol.hpp`)** | `shared/include/tr/protocol.hpp`, `shared/include/tr/payloads.hpp` | [ICD_AND_PROTOCOLS.md](ICD_AND_PROTOCOLS.md), [PROTOCOL.md](PROTOCOL.md) | Satu framing biner `0xAA` v1 (header 13 byte, CRC-16/CCITT-FALSE), payload `kModuleCommand`/`kModuleFeedback` sesuai ICD §2.3/§2.4, tanpa framing kedua; `master/` dan `slave/` keduanya kompilasi bersih. | P + C + R + T | Golden bytes dan vector corrupt/truncated lulus; build endpoint; tidak ada pin/hardware gate. |

---

## Fase 1: Firmware Slave Andal (AS5600 / Hybrid, Encoder Drive, & Feedback)

*Tujuan: Ketiga modul swerve patuh pada target sudut & kecepatan, tahan gangguan I2C, dan melaporkan odometri akurat ke Master.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | Skills domain | Gate spesifik / dependensi |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **T1.1** | **Integrasi Sensor Steering AS5600 / Mode Hybrid** | `slave/src/main.cpp`, `slave/lib/as5600/`, `slave/config/config.h` | [HARDWARE_MAPPING.md](HARDWARE_MAPPING.md), [DECISIONS.md](DECISIONS.md) (ADR-003) | Alokasi AS5600 pada `I2C2` (`PB10`/`PB11`) dengan *I2C timeout & bus recovery*; dukung flag pemilihan `STEER_MODE_HYBRID` (instant zeroing AS5600 + PID kuadratur $500\text{ Hz}$) dan `STEER_MODE_AS5600_ONLY`. | E + P + R + T | T0 selesai; timeout/recovery/fallback unit; build slave; bench magnet/zero dan budget loop terukur. |
| **T1.2** | **Verifikasi Pembacaan Encoder Drive & Mode Tuning** | `slave/src/main.cpp`, `slave/config/config.h` | [ICD_AND_PROTOCOLS.md](ICD_AND_PROTOCOLS.md), [TEST_AND_CALIBRATION.md](TEST_AND_CALIBRATION.md) | Encoder drive (`PA9`/`PA10` atau pin fisik terkonfirmasi) terbaca akurat dalam satuan $\text{rps}$ terfilter; operasi normal tetap *open-loop* PWM sampai tuning selesai; Web Serial PID Tuner dapat melakukan tuning loop `S` dan `D` untuk Modul 1–3. | E + P + R | Pin/rasio encoder fisik terkonfirmasi; count/sign/rps; build slave/bridge terdampak; bench tuning MOD 1–3. |
| **T1.3** | **Migrasi Drive Closed-Loop Velocity PID & Watchdog Ketat** | `slave/src/main.cpp`, `slave/lib/pid_tuning/` | [TEST_AND_CALIBRATION.md](TEST_AND_CALIBRATION.md), [STATE_MACHINE_AND_FMEA.md](STATE_MACHINE_AND_FMEA.md) | Setelah gain hasil uji lantai masuk ke `config.h`, aktifkan *closed-loop velocity PID* (`Feedforward + PI`) pada operasi normal; perpendek watchdog timeout dari $500\text{ ms}$ menjadi $100\text{--}150\text{ ms}$; dukung pengereman aktif (*active brake*) saat perintah kecepatan $0$ di Ramp. | E + P + R + T | T1.2 dan tuning lantai lulus; watchdog/ramp brake negative tests; build slave; uji beban dan fault fisik. |
| **T1.4** | **Paket Umpan Balik `kModuleFeedback` (`0xAA` v1 + CRC-16)** | `slave/src/main.cpp`, `master/src/main.cpp` | [ICD_AND_PROTOCOLS.md](ICD_AND_PROTOCOLS.md) | Slave mengirim sudut steering, *signed cumulative drive ticks*, kecepatan roda, quality/fault/homing pada $50\text{--}100\text{ Hz}$ memakai frame `kModuleFeedback` 12 byte dengan CRC-16/CCITT-FALSE yang sama; Master memvalidasi CRC dan menandai stale setelah `protocol.feedback_timeout_ms` (150 ms). | E + P + C + R + T | CRC/cumulative ticks/drop/stale tests; build master/slave; rate terukur di hardware. |

---

## Fase 2: Kendali Manual Cerdas & Gripper Solenoid Mandiri di Teensy (`master/`)

*Tujuan: Robot mencapai Tingkat Cadangan 1 (siap tanding $100\%$ mandiri di Teensy tanpa laptop/ROS 2).*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | Skills domain | Gate spesifik / dependensi |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **T2.1** | **Bantuan Drive Operator & Pengaman Gerak Swerve** | `master/src/main.cpp`, `master/lib/imu/` | [SYSTEM_REFERENCE_AND_GUIDE.md](SYSTEM_REFERENCE_AND_GUIDE.md), [OPERATOR_UX.md](OPERATOR_UX.md) | Implementasi *deadzone* ($8\text{--}12\%$), kurva *expo*, *field-centric* (IMU `BNO055` + tombol *Reset Yaw* & *toggle Robot-Centric*), *heading hold*, *snap-to-angle* D-pad, *slew rate limiter*, desaturasi modul, dan *cosine velocity scaling*. | E + P + C + R + T | Fase 1 selesai; native transform/deadzone/limit/sudut; build master; manual override/assist bench lalu lantai. |
| **T2.2** | **FSM Non-Blocking Gripper Solenoid/Pneumatik + Interlock** | `master/lib/gripper/` *(baru)*, `master/src/main.cpp` | [STATE_MACHINE_AND_FMEA.md](STATE_MACHINE_AND_FMEA.md), [OPERATOR_UX.md](OPERATOR_UX.md) | FSM non-blocking lengkap (`IDLE_EMPTY` hingga `RELEASE_MUSTIKA`) tanpa `delay()`; interlock keras batas $3$ blok, *mutex* Mustika, *Zero-Floor-Touch*, konfirmasi tahan tombol $300\text{ ms}$ untuk Mustika, dan *safe state* katup solenoid; lulus uji unit di `native`. | E + P + R + T | Keputusan safety gripper diselesaikan; matriks transisi/interlock/chord/timeout/Retry; build master; retensi/lift fisik. |
| **T2.3** | **FSM Sistem Utama, E-Stop Fisik, Mode Retry & Indikator** | `master/src/main.cpp` | [STATE_MACHINE_AND_FMEA.md](STATE_MACHINE_AND_FMEA.md), [OPERATOR_UX.md](OPERATOR_UX.md) | Implementasi `BOOT`, `HOMING_INIT`, `IDLE_READY`, `MANUAL_DRIVE`, `RETRY_HOLD`, `FAILSAFE_STOP`, dan `ESTOP_LATCHED` (dengan wajib *Re-Arm*); pola LED & buzzer mencerminkan jumlah blok, mode, dan *error*. | E + P + R + T | Fault/latch/neutral/re-arm tests; build master; E-Stop hardwired dan indikator dibuktikan, bukan tombol software. |
| **T2.4** | **Odometri Swerve Lokal, Pagar Virtual & SD Card Logger** | `master/lib/odometry/`, `master/src/main.cpp` | [HANDOVER_AND_FIELD_LOGIC.md](HANDOVER_AND_FIELD_LOGIC.md), [DEV_SETUP.md](DEV_SETUP.md) | Perhitungan odometri 3 roda (*forward kinematics* + kompensasi *pitch* Ramp $\cos(9.7^\circ)$), pagar virtual Transfer Area ($x \le 2500\text{ mm}$ Red / $x \ge 8500\text{ mm}$ Blue) berbasis *footprint* dinamis, serta SD card logger non-blocking. | E + P + C + R + T | Native odom/proyeksi/mirror/pitch; build master; SD worst-case timing/overflow dan batas footprint terukur. |

---

## Fase 3: Integrasi micro-ROS & Lokalisasi EKF di Laptop (Distrobox ROS 2 Humble)

*Tujuan: Menghubungkan Teensy ke ROS 2 secara bersih tanpa mengganggu kemandirian jalur joystick.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | Skills domain | Gate spesifik / dependensi |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **T3.1** | **Node micro-ROS `swerve_base` dengan Auto-Reconnect** | `master/platformio.ini`, `master/src/main.cpp` | [ICD_AND_PROTOCOLS.md](ICD_AND_PROTOCOLS.md), [DEV_SETUP.md](DEV_SETUP.md) | Hapus semua `Serial.print` debug dari USB `Serial`; aktifkan `micro_ros_platformio` dengan *agent ping state machine*; publish `/wheel/odom` ($50\text{ Hz}$), `/imu/data`, `/tr/joy_override`, `/tr/estop_state`, `/tr/gripper/state`; subscribe `/cmd_vel` & `/tr/gripper/cmd`; cabut-pasang kabel USB tidak memblokir joystick. | E + P + C + D + H + R | Fase 2 mandiri lulus; build master; sesi micro-ROS/topik; USB loss saat manual vs ROS dan reconnect bench. |
| **T3.2** | **Paket `tr_interfaces` & `tr_description` (URDF & TF)** | `ros2_ws/src/tr_interfaces/`, `tr_description/` | [ICD_AND_PROTOCOLS.md](ICD_AND_PROTOCOLS.md), [HANDOVER_AND_FIELD_LOGIC.md](HANDOVER_AND_FIELD_LOGIC.md) | Definisi message/action/service kustom selesai dan `colcon build` bersih; URDF 3-wheel swerve menerbitkan *static TF* (`base_link` ke IMU, 3 modul, dan `gripper_link`); terverifikasi rapi di RViz2. | D + H + R + T | Kontrak interface lokal/host disetujui; colcon build/test; endpoint/URDF dan satu pemilik TF; model joint terverifikasi. |
| **T3.3** | **Konfigurasi EKF `robot_localization` (`tr_localization`)** | `ros2_ws/src/tr_localization/` | [ICD_AND_PROTOCOLS.md](ICD_AND_PROTOCOLS.md), [TEST_AND_CALIBRATION.md](TEST_AND_CALIBRATION.md) | Node `ekf_filter_node` ($50\text{ Hz}$, `two_d_mode: true`) menjadi pemilik tunggal TF `odom` $\rightarrow$ `base_footprint`; memfusi `/wheel/odom` + `/imu/data`; lulus uji garis lurus $3\text{ m}$, putar $360^\circ$, dan persegi $1 \times 1\text{ m}$ dengan nilai *drift* tercatat via `rosbag2`. | D + H + R | Interface/odom valid; colcon build/test; TF/EKF config; replay bila ada; 3 m/360°/persegi dengan drift tercatat. |

---

## Fase 4: Navigasi Holonomik Nav2 & Abstraksi Gripper ROS 2

*Tujuan: Membangun lapisan otonom holonomik, peta lapangan Red/Blue, serta Action Server gripper.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | Skills domain | Gate spesifik / dependensi |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **T4.1** | **Konfigurasi `twist_mux` & Nav2 MPPI Omni (`tr_navigation`)** | `ros2_ws/src/tr_navigation/` | [SYSTEM_REFERENCE_AND_GUIDE.md](SYSTEM_REFERENCE_AND_GUIDE.md), [HANDOVER_AND_FIELD_LOGIC.md](HANDOVER_AND_FIELD_LOGIC.md) | Konfigurasi MPPI mode Omni dengan 2 profil kecepatan (jelajah & *docking*), peta halangan $11000 \times 11000\text{ mm}$, *keep-out mask* area lawan & Level 1, serta *footprint* dinamis; `/tr/joy_override` membatalkan gerak Nav2 dalam $< 50\text{ ms}$. | D + H + R + T | Fase 3 selesai; plugin MPPI versi Humble dicek; colcon build/test; Omni/mux/cancel <50 ms/footprint/keep-out. |
| **T4.2** | **Service Sisi Tim Red/Blue & Peta Waypoint Lapangan** | `ros2_ws/src/tr_navigation/` | [HANDOVER_AND_FIELD_LOGIC.md](HANDOVER_AND_FIELD_LOGIC.md) | Implementasi `/tr/field/set_side` yang mencerminkan seluruh waypoint (Start, Storage, Ramp, Transfer Area, 12 sel Grid Sky Block, Mustika Pillar) dan *keep-out mask* secara otomatis. | C + D + H + R + T | Mirror involution/pose/waypoint/batas; kontrak sinkronisasi side ke Teensy disetujui; colcon build/test; standalone side. |
| **T4.3** | **Action Server Gripper ROS 2 (`tr_gripper`)** | `ros2_ws/src/tr_gripper/` | [ICD_AND_PROTOCOLS.md](ICD_AND_PROTOCOLS.md), [STATE_MACHINE_AND_FMEA.md](STATE_MACHINE_AND_FMEA.md) | Action `/tr/gripper/execute` membungkus `/tr/gripper/cmd` dan memantau `/tr/gripper/state` dengan timeout eksplisit, melaporkan `SUCCEEDED`/`ABORTED` secara presisi. | D + H + R + T | Action timeout/cancel/duplicate/result/override tests; colcon build/test; tidak ada bypass interlock lokal. |
| **T4.4** | **Antarmuka Sensor Relokalisasi Opsional (ToF / LiDAR)** *(Opsional)* | `ros2_ws/src/tr_localization/`, `master/` | [DECISIONS.md](DECISIONS.md) (ADR-008) | Hanya dikerjakan jika sensor fisik tersedia: tambahkan parameter opsional untuk *wall-following* Koridor Barat, penjaga tepi Ramp, dan reset *drift* terhadap Dinding L1 tanpa memutus mode inti Odometri+IMU. | D + H + R | Opsional: sensor fisik tersedia; build target terdampak; hilang sensor tidak mematikan odom+IMU; bukti relokalisasi. |

---

## Fase 5: Orkestrasi Makro Semi-Auto & Pengujian Match 180 Detik

*Tujuan: Menyatukan navigasi dan gripper menjadi siklus cepat yang konsisten dan teruji terhadap seluruh mode kegagalan.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | Skills domain | Gate spesifik / dependensi |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **T5.1** | **Orkestrator Makro E-Trip, S-Trip & Mustika (`tr_mission`)** | `ros2_ws/src/tr_mission/` | [STATE_MACHINE_AND_FMEA.md](STATE_MACHINE_AND_FMEA.md), [HANDOVER_AND_FIELD_LOGIC.md](HANDOVER_AND_FIELD_LOGIC.md) | Implementasi `/tr/mission/run_macro` (E-Trip 3 blok, S-Trip 3 blok, Mustika Trip dengan henti *handover* menunggu tombol operator) serta `/tr/mission/trigger_retry`; setiap gerakan stick membatalkan makro seketika. | D + H + R + T | Fase 4 selesai; integrasi macro/preemption/Retry/chord; colcon build/test; handover menunggu operator, bukan TR–BR signal. |
| **T5.2** | **Uji Validasi Ramp, FMEA & Ketahanan (*Stress Test*)** | Seluruh sistem | [STATE_MACHINE_AND_FMEA.md](STATE_MACHINE_AND_FMEA.md), [TEST_AND_CALIBRATION.md](TEST_AND_CALIBRATION.md) | Lulus uji Ramp 10x berturut-turut membawa 3 blok, uji putus sinyal joystick di tengah Ramp, uji E-Stop saat membawa blok, uji cabut USB, dan uji pagar virtual Transfer Area. | R + V | Izin fisik terpisah; bukti ramp 10x, RF/USB loss, E-Stop/re-arm, retensi dan pagar; fault yang belum diuji tetap BLOCKED. |
| **T5.3** | **Simulasi Match 180 Detik & Pembekuan Rilis (`v1.0`)** | Seluruh sistem | [TEST_AND_CALIBRATION.md](TEST_AND_CALIBRATION.md), [OPERATOR_UX.md](OPERATOR_UX.md) | Simulasi penuh rasio 2 E-Trip : 1 S-Trip + Mustika bersama BR/tiruan BR; analisis waktu siklus dari log SD card / `rosbag2`; tag rilis `v1.0-match-freeze` dan flash papan cadangan. | R + V | T5.2 lulus; log 180 s/cycle time dan identitas artefak; tag/flash cadangan hanya dengan izin tersendiri; bukan aksi otomatis. |
