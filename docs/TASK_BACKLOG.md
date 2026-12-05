# Task Backlog Eksekusi Programming — Swerve TR

Dokumen ini memecah keseluruhan rencana pengembangan **Navigasi Swerve 3 Roda** dan **Gripper Solenoid/Pneumatik** (ROS 2 + micro-ROS) menjadi daftar tugas atomik dan berurutan yang siap dieksekusi oleh *coding agents*.

**Aturan Eksekusi**:

* Kerjakan tugas **secara berurutan per fase**; jangan melompat ke fase berikutnya sebelum *Acceptance Criteria* fase saat ini terpenuhi.

* **Satu tugas = satu commit / pull request** yang dapat dikompilasi dan diuji terpisah.

* Setiap tugas harus diakhiri dengan kondisi robot tetap bisa dikendarai (*always drivable*).

## Fase 0: Pembersihan Fondasi & Perbaikan Bug Eksisting

*Tujuan: Menghapus seluruh kontradiksi koordinat, duplikasi kode, dan bug prototipe sebelum menambah fitur baru.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | 
| ----- | ----- | ----- | ----- | ----- | 
| **T0.1** | **Konsolidasi Kinematika REP-103** | `master/lib/kinematics/`, `master/src/main.cpp` | `AGENTS.md`, `HARDWARE_MAPPING.md` | Hapus duplikasi `Kinematic3`; perbaiki ketidakcocokan konstruktor `Kinematic`; samakan sumbu ke REP-103 ($+X$ maju, $+Y$ kiri, $+\omega_z$ CCW); proyek `master/` kompilasi bersih (`pio run`). | 
| **T0.2** | **Unit Test Kinematika & Optimasi** $180^\circ$ **(Native PC)** | `master/test/`, `master/platformio.ini` | `TEST_AND_CALIBRATION.md` | Uji *round-trip* (inverse $\rightarrow$ forward) lulus dengan galat $< 10^{-4}$ untuk semua arah dan rotasi; uji optimasi sudut $180^\circ$ lulus pada `pio test -e native`. | 
| **T0.3** | **Sinkronisasi Pemetaan UART & Geometri Modul** | `master/src/main.cpp`, `slave/config/config.h` | `HARDWARE_MAPPING.md` | Perbaiki ketidaksinkronan komentar vs variabel `Serial3`/`Serial4`; samakan konstanta jarak modul dan diameter roda ke nilai fisik terukur; bersihkan definisi pin solenoid lama di `slave/config/config.h`; perbaiki typo pada `hw-993-code/platformio.ini`. | 
| **T0.4** | **Header Protokol Bersama (`protocol.h`)** | Shared include `master/` & `slave/` | `ICD_AND_PROTOCOLS.md` | Struktur paket `DriveCmd` (`0xAA`) dan definisi awal `FeedbackPkt` (`0xBB`) diletakkan di satu definisi konsisten; `master/` dan `slave/` keduanya kompilasi bersih. | 

## Fase 1: Firmware Slave Andal (AS5600 / Hybrid, Encoder Drive, & Feedback)

*Tujuan: Ketiga modul swerve patuh pada target sudut & kecepatan, tahan gangguan I2C, dan melaporkan odometri akurat ke Master.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | 
| ----- | ----- | ----- | ----- | ----- | 
| **T1.1** | **Integrasi Sensor Steering AS5600 / Mode Hybrid** | `slave/src/main.cpp`, `slave/lib/as5600/`, `slave/config/config.h` | `HARDWARE_MAPPING.md`, `DECISIONS.md` (ADR-003) | Alokasi AS5600 pada `I2C2` (`PB10`/`PB11`) dengan *I2C timeout & bus recovery*; dukung flag pemilihan `STEER_MODE_HYBRID` (instant zeroing AS5600 + PID kuadratur $500\text{ Hz}$) dan `STEER_MODE_AS5600_ONLY`. | 
| **T1.2** | **Verifikasi Pembacaan Encoder Drive & Mode Tuning** | `slave/src/main.cpp`, `slave/config/config.h` | `ICD_AND_PROTOCOLS.md`, `TEST_AND_CALIBRATION.md` | Encoder drive (`PA9`/`PA10` atau pin fisik terkonfirmasi) terbaca akurat dalam satuan $\text{rps}$ terfilter; operasi normal tetap *open-loop* PWM sampai tuning selesai; Web Serial PID Tuner dapat melakukan tuning loop `S` dan `D` untuk Modul 1–3. | 
| **T1.3** | **Migrasi Drive Closed-Loop Velocity PID & Watchdog Ketat** | `slave/src/main.cpp`, `slave/lib/pid_tuning/` | `TEST_AND_CALIBRATION.md`, `STATE_MACHINE_AND_FMEA.md` | Setelah gain hasil uji lantai masuk ke `config.h`, aktifkan *closed-loop velocity PID* (`Feedforward + PI`) pada operasi normal; perpendek watchdog timeout dari $500\text{ ms}$ menjadi $100\text{--}150\text{ ms}$; dukung pengereman aktif (*active brake*) saat perintah kecepatan $0$ di Ramp. | 
| **T1.4** | **Paket Umpan Balik `FeedbackPkt` (`0xBB` + CRC-8)** | `slave/src/main.cpp`, `master/src/main.cpp` | `ICD_AND_PROTOCOLS.md` | Slave mengirim sudut steering aktual, *signed cumulative drive ticks*, kecepatan roda, dan `status_flags` pada $50\text{--}100\text{ Hz}$ dengan CRC-8; Master memvalidasi CRC dan mendeteksi modul `STALE` ($> 50\text{ ms}$). | 

## Fase 2: Kendali Manual Cerdas & Gripper Solenoid Mandiri di Teensy (`master/`)

*Tujuan: Robot mencapai Tingkat Cadangan 1 (siap tanding* $100\%$ *mandiri di Teensy tanpa laptop/ROS 2).*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | 
| ----- | ----- | ----- | ----- | ----- | 
| **T2.1** | **Bantuan Drive Operator & Pengaman Gerak Swerve** | `master/src/main.cpp`, `master/lib/imu/` | `SYSTEM_REFERENCE_AND_GUIDE.md`, `OPERATOR_UX.md` | Implementasi *deadzone* ($8\text{--}12\%$), kurva *expo*, *field-centric* (IMU `BNO055` + tombol *Reset Yaw* & *toggle Robot-Centric*), *heading hold*, *snap-to-angle* D-pad, *slew rate limiter*, desaturasi modul, dan *cosine velocity scaling*. | 
| **T2.2** | **FSM Non-Blocking Gripper Solenoid/Pneumatik + Interlock** | `master/lib/gripper/` *(baru)*, `master/src/main.cpp` | `STATE_MACHINE_AND_FMEA.md`, `OPERATOR_UX.md` | FSM non-blocking lengkap (`IDLE_EMPTY` hingga `RELEASE_MUSTIKA`) tanpa `delay()`; interlock keras batas $3$ blok, *mutex* Mustika, *Zero-Floor-Touch*, konfirmasi tahan tombol $300\text{ ms}$ untuk Mustika, dan *safe state* katup solenoid; lulus uji unit di `native`. | 
| **T2.3** | **FSM Sistem Utama, E-Stop Fisik, Mode Retry & Indikator** | `master/src/main.cpp` | `STATE_MACHINE_AND_FMEA.md`, `OPERATOR_UX.md` | Implementasi `BOOT`, `HOMING_INIT`, `IDLE_READY`, `MANUAL_DRIVE`, `RETRY_HOLD`, `FAILSAFE_STOP`, dan `ESTOP_LATCHED` (dengan wajib *Re-Arm*); pola LED & buzzer mencerminkan jumlah blok, mode, dan *error*. | 
| **T2.4** | **Odometri Swerve Lokal, Pagar Virtual & SD Card Logger** | `master/lib/odometry/`, `master/src/main.cpp` | `HANDOVER_AND_FIELD_LOGIC.md`, `DEV_SETUP.md` | Perhitungan odometri 3 roda (*forward kinematics* + kompensasi *pitch* Ramp $\cos(9.7^\circ)$), pagar virtual Transfer Area ($x \le 2500\text{ mm}$ Red / $x \ge 8500\text{ mm}$ Blue) berbasis *footprint* dinamis, serta SD card logger non-blocking. | 

## Fase Vision: Pengambilan Berbantuan Vision (Roadmap Phase 3)

*Dikerjakan setelah Fase 2 dan sebelum Fase 3 di bawah. Penomoran fase backlog berbeda dari roadmap. Bagian micro-ROS minimum dari T3.1 ikut dimajukan lewat V.3.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) |
| ----- | ----- | ----- | ----- | ----- |
| **V.1** | **Jalankan `vision_swerve` dengan Kamera Asli** | repo `vision-swerve-robot` | `ICD_AND_PROTOCOLS.md` | Build di workspace ROS 2 dan berjalan di laptop; FPS dan latensi tercatat; kamera putus dilaporkan. |
| **V.2** | **Kalibrasi Vision** | `vision_params.yaml` | `TEST_AND_CALIBRATION.md` | HSV, ROI, `focal_length_px`, ukuran lapangan dan posisi kamera terisi; galat jarak diukur dengan meteran. |
| **V.3** | **Teensy Menerima Permintaan dari Host** | `firmware/teensy-master/` | `ICD_AND_PROTOCOLS.md`, `STATE_MACHINE_AND_FMEA.md` | Subscribe `/tr/gripper/cmd` dan `/cmd_vel` dengan timeout; stick, E-Stop dan putus USB membatalkan; uji unit lulus. |
| **V.4** | **Node Trigger & Alignment** | `ros2_ws/src/` | `ICD_AND_PROTOCOLS.md`, `OPERATOR_UX.md` | Mode *log-only* dulu; satu permintaan per target; tidak pernah meminta rilis atau serah terima Mustika. |
| **V.5** | **Uji Bertahap Auto-Grip** | Seluruh sistem | `TEST_AND_CALIBRATION.md` | Lulus uji Bagian 9 pada `TEST_AND_CALIBRATION.md`. |

## Fase 3: Integrasi micro-ROS & Lokalisasi EKF di Laptop (Distrobox ROS 2 Humble)

*Tujuan: Menghubungkan Teensy ke ROS 2 secara bersih tanpa mengganggu kemandirian jalur joystick.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | 
| ----- | ----- | ----- | ----- | ----- | 
| **T3.1** | **Node micro-ROS `swerve_base` dengan Auto-Reconnect** | `master/platformio.ini`, `master/src/main.cpp` | `ICD_AND_PROTOCOLS.md`, `DEV_SETUP.md` | Hapus semua `Serial.print` debug dari USB `Serial`; aktifkan `micro_ros_platformio` dengan *agent ping state machine*; publish `/wheel/odom` ($50\text{ Hz}$), `/imu/data`, `/tr/joy_override`, `/tr/estop_state`, `/tr/gripper/state`; subscribe `/cmd_vel` & `/tr/gripper/cmd`; cabut-pasang kabel USB tidak memblokir joystick. | 
| **T3.2** | **Paket `tr_interfaces` & `tr_description` (URDF & TF)** | `ros2_ws/src/tr_interfaces/`, `tr_description/` | `ICD_AND_PROTOCOLS.md`, `HANDOVER_AND_FIELD_LOGIC.md` | Definisi message/action/service kustom selesai dan `colcon build` bersih; URDF 3-wheel swerve menerbitkan *static TF* (`base_link` ke IMU, 3 modul, dan `gripper_link`); terverifikasi rapi di RViz2. | 
| **T3.3** | **Konfigurasi EKF `robot_localization` (`tr_localization`)** | `ros2_ws/src/tr_localization/` | `ICD_AND_PROTOCOLS.md`, `TEST_AND_CALIBRATION.md` | Node `ekf_filter_node` ($50\text{ Hz}$, `two_d_mode: true`) menjadi pemilik tunggal TF `odom` $\rightarrow$ `base_footprint`; memfusi `/wheel/odom` + `/imu/data`; lulus uji garis lurus $3\text{ m}$, putar $360^\circ$, dan persegi $1 \times 1\text{ m}$ dengan nilai *drift* tercatat via `rosbag2`. | 

## Fase 4: Navigasi Holonomik Nav2 & Abstraksi Gripper ROS 2

*Tujuan: Membangun lapisan otonom holonomik, peta lapangan Red/Blue, serta Action Server gripper.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | 
| ----- | ----- | ----- | ----- | ----- | 
| **T4.1** | **Konfigurasi `twist_mux` & Nav2 MPPI Omni (`tr_navigation`)** | `ros2_ws/src/tr_navigation/` | `SYSTEM_REFERENCE_AND_GUIDE.md`, `HANDOVER_AND_FIELD_LOGIC.md` | Konfigurasi MPPI mode Omni dengan 2 profil kecepatan (jelajah & *docking*), peta halangan $11000 \times 11000\text{ mm}$, *keep-out mask* area lawan & Level 1, serta *footprint* dinamis; `/tr/joy_override` membatalkan gerak Nav2 dalam $< 50\text{ ms}$. | 
| **T4.2** | **Service Sisi Tim Red/Blue & Peta Waypoint Lapangan** | `ros2_ws/src/tr_navigation/` | `HANDOVER_AND_FIELD_LOGIC.md` | Implementasi `/tr/field/set_side` yang mencerminkan seluruh waypoint (Start, Storage, Ramp, Transfer Area, 12 sel Grid Sky Block, Mustika Pillar) dan *keep-out mask* secara otomatis. | 
| **T4.3** | **Action Server Gripper ROS 2 (`tr_gripper`)** | `ros2_ws/src/tr_gripper/` | `ICD_AND_PROTOCOLS.md`, `STATE_MACHINE_AND_FMEA.md` | Action `/tr/gripper/execute` membungkus `/tr/gripper/cmd` dan memantau `/tr/gripper/state` dengan timeout eksplisit, melaporkan `SUCCEEDED`/`ABORTED` secara presisi. | 
| **T4.4** | **Antarmuka Sensor Relokalisasi Opsional (ToF / LiDAR)** *(Opsional)* | `ros2_ws/src/tr_localization/`, `master/` | `DECISIONS.md` (ADR-008) | Hanya dikerjakan jika sensor fisik tersedia: tambahkan parameter opsional untuk *wall-following* Koridor Barat, penjaga tepi Ramp, dan reset *drift* terhadap Dinding L1 tanpa memutus mode inti Odometri+IMU. | 

## Fase 5: Orkestrasi Makro Semi-Auto & Pengujian Match 180 Detik

*Tujuan: Menyatukan navigasi dan gripper menjadi siklus cepat yang konsisten dan teruji terhadap seluruh mode kegagalan.*

| ID | Tugas | Ruang Lingkup | Referensi Wajib | Kriteria Selesai (*Acceptance Criteria*) | 
| ----- | ----- | ----- | ----- | ----- | 
| **T5.1** | **Orkestrator Makro E-Trip, S-Trip & Mustika (`tr_mission`)** | `ros2_ws/src/tr_mission/` | `STATE_MACHINE_AND_FMEA.md`, `HANDOVER_AND_FIELD_LOGIC.md` | Implementasi `/tr/mission/run_macro` (E-Trip 3 blok, S-Trip 3 blok, Mustika Trip dengan henti *handover* menunggu tombol operator) serta `/tr/mission/trigger_retry`; setiap gerakan stick membatalkan makro seketika. | 
| **T5.2** | **Uji Validasi Ramp, FMEA & Ketahanan (*Stress Test*)** | Seluruh sistem | `STATE_MACHINE_AND_FMEA.md`, `TEST_AND_CALIBRATION.md` | Lulus uji Ramp 10x berturut-turut membawa 3 blok, uji putus sinyal joystick di tengah Ramp, uji E-Stop saat membawa blok, uji cabut USB, dan uji pagar virtual Transfer Area. | 
| **T5.3** | **Simulasi Match 180 Detik & Pembekuan Rilis (`v1.0`)** | Seluruh sistem | `TEST_AND_CALIBRATION.md`, `OPERATOR_UX.md` | Simulasi penuh rasio 2 E-Trip : 1 S-Trip + Mustika bersama BR/tiruan BR; analisis waktu siklus dari log SD card / `rosbag2`; tag rilis `v1.0-match-freeze` dan flash papan cadangan. | 
