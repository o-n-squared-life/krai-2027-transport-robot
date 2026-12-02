# Panduan Lingkungan Pengembangan, Build & Logging — Swerve TR

Dokumen ini mendefinisikan standar alur kerja pengembangan (*development workflow*), konfigurasi sistem operasi **Arch Linux + Distrobox (ROS 2 Humble)**, build **PlatformIO**, pengujian *native*, serta skema perekaman data (*logging & telemetry*) bagi pengembang dan *coding agents*.

---

## 1. Arsitektur Lingkungan Pengembangan (Host Laptop)

* **Sistem Operasi Host**: Arch Linux.
* **Platform Embedded**: PlatformIO CLI / VS Code berjalan langsung di host Arch Linux untuk kompilasi dan *flashing* `master/` (Teensy 4.1), `slave/` (STM32), dan `tuning-bridge/` (Teensy 4.1).
* **Platform ROS 2**: ROS 2 Humble berjalan di dalam container **Distrobox** (berbasis Ubuntu 22.04) yang menjalankan `micro_ros_agent`, workspace `ros2_ws/`, RViz2, dan `rosbag2`.
* **Browser Tuning PID**: Chrome, Chromium, atau Edge pada host Arch Linux (dibutuhkan untuk dukungan API **Web Serial**; Firefox tidak didukung).

---

## 2. Konfigurasi Akses Serial USB (Arch Linux $\leftrightarrow$ Distrobox)

Kesalahan izin perangkat serial adalah kendala paling umum pada kombinasi Arch Linux dan Distrobox. Patuhi aturan khusus host Arch berikut:

1. **Grup Serial Host Arch (`uucp`, bukan `dialout`)**:
   * Pada Arch Linux, perangkat `/dev/ttyACM0` (Teensy) dan `/dev/ttyUSB0` (USB-TTL debug) dimiliki oleh grup **`uucp`** (bukan `dialout` seperti di Ubuntu/Debian).
   * Pastikan akun pengguna host Arch tergabung pada grup `uucp` lalu lakukan login ulang agar perubahan sesi berlaku.
2. **Aturan `udev` Teensy & ST-Link**:
   * Pasang aturan `udev` resmi untuk Teensy (`00-teensy.rules`) dan ST-Link di host Arch agar *flashing* PlatformIO dan akses Web Serial browser tidak memerlukan hak `root`.
3. **Penerusan Perangkat ke Container Distrobox**:
   * Pastikan perangkat serial `/dev/ttyACM0` (atau seluruh direktori `/dev/serial`) dapat diakses dari dalam container Distrobox ROS 2 Humble (melalui flag penerusan perangkat saat pembuatan container atau akses grup perangkat yang cocok).
   * Verifikasi dari dalam container Distrobox bahwa `/dev/ttyACM0` terbaca dan memiliki izin baca–tulis sebelum menjalankan `micro_ros_agent`.

---

## 3. Alur Build & Verifikasi per Sub-Proyek

*Coding agent* wajib memverifikasi kompilasi pada sub-proyek yang disentuh tanpa mengunggah otomatis ke perangkat keras.

### 3.1 Firmware Embedded (PlatformIO)

| Sub-Proyek | Target Board | Kapan Dikompilasi / Di-flash | Catatan Kritis |
| :--- | :--- | :--- | :--- |
| **`master/`** | Teensy 4.1 | Operasi normal robot, uji joystick, gripper, dan koneksi micro-ROS. | Jangan biarkan `tuning-bridge/` terpasang saat robot masuk lapangan. |
| **`slave/`** | 3x STM32 | Perubahan loop steering ($500\text{ Hz}$), drive ($100\text{ Hz}$), AS5600, encoder drive, atau protokol UART. | Setiap modul memakai flag kalibrasi/ID modul masing-masing (`MOD_ID 1/2/3`). |
| **`tuning-bridge/`** | Teensy 4.1 *(Sementara)* | Hanya saat sesi tuning PID memakai Web Serial GUI. | Tidak membaca joystick dan tidak menjalankan kinematika. Wajib flash balik ke `master/` selesai tuning. |
| **`master/` (Env `native`)** | PC Host (x86_64) | Uji unit otomatis kinematika REP-103, optimasi $180^\circ$, FSM gripper, dan parser protokol. | Wajib dijalankan dan lulus **sebelum** meminta pengguna menguji di robot fisik. |

### 3.2 Workspace ROS 2 (Di Dalam Distrobox Humble)
* Gunakan `colcon build` dengan mode `--symlink-install` untuk paket Python/konfigurasi agar perubahan parameter YAML dan launch file langsung aktif tanpa build ulang penuh.
* Selalu jalankan *source* lingkungan ROS 2 Humble terlebih dahulu sebelum *source* file setup lokal `ros2_ws/install/setup.bash`.
* Untuk verifikasi cepat koneksi micro-ROS dari dalam Distrobox:
  1. Jalankan `micro_ros_agent` pada transport serial `/dev/ttyACM0` dengan baud $115200$ (atau sesuai konfigurasi build Teensy).
  2. Di terminal Distrobox kedua, periksa kemunculan node `swerve_base` serta daftar topik (`/cmd_vel`, `/wheel/odom`, `/imu/data`, `/tr/gripper/state`).
  3. Ukur frekuensi publikasi (`/wheel/odom` target $50\text{ Hz}$) dan lakukan uji gerak kecil melalui publikasi `/cmd_vel` dengan **roda terangkat dari lantai**.

---

## 4. Alur Sesi Tuning PID (Web Serial)

1. Pastikan STM32 pada modul yang diuji sudah ter-flash `slave/` terbaru dan pin encoder drive/AS5600 sudah diverifikasi.
2. Flash Teensy 4.1 sementara dengan firmware `tuning-bridge/`.
3. Angkat seluruh roda robot dari lantai dan siapkan pemutus daya fisik (E-Stop).
4. Buka `tools/pid-tuner/swerve-pid-tuner.html` di Chrome/Chromium, hubungkan ke port Teensy (`/dev/ttyACM0`, baud $115200$), lalu pilih `MOD 1`, `MOD 2`, atau `MOD 3`.
5. Ekspor hasil grafik respons *step* ke CSV dan salin konstanta gain final ($K_p, K_i, K_d, K_f$) ke konfigurasi per modul pada `slave/config/config.h`.
6. Setelah selesai tuning, **flash kembali Teensy 4.1 dengan firmware `master/`** dan verifikasi kendali joystick.

---

## 5. Skema Logging & Telemetri (SD Card Teensy & `rosbag2`)

Karena waktu pertandingan hanya $180\text{ detik}$, perbaikan kecepatan siklus dan pelacakan kegagalan harus berbasis data terukur, bukan tebakan.

### 5.1 Logging Lokal di SD Card Teensy 4.1 (Aktif Saat Match Tanpa Laptop)
* **Prinsip Non-Blocking**: Penulisan ke SD card **dilarang** memblokir loop kendali $100\text{--}200\text{ Hz}$. Gunakan *ring buffer* memori di RAM yang ditulis ke SD card dalam blok tetap secara periodik (misal setiap $100\text{--}200\text{ ms}$) dengan frekuensi sampel $20\text{--}50\text{ Hz}$.
* **Penamaan File**: Buat file baru otomatis per sesi *boot* dengan nomor urut (`RUN_0001.CSV`, `RUN_0002.CSV`, dst.) agar rekaman lama tidak tertimpa.
* **Kolom Wajib per Baris Log**:
  1. `time_ms`: Stempel waktu sejak *boot* (ms).
  2. `sys_state` & `grip_state`: Kode state FSM utama dan FSM gripper.
  3. `block_count` & `has_mustika`: Jumlah blok dan status Mustika.
  4. `cmd_vx`, `cmd_vy`, `cmd_wz`: Perintah kecepatan setelah *slew rate* dan pagar virtual.
  5. `odom_x`, `odom_y`, `imu_yaw`, `imu_pitch`: Estimasi pose lokal dan kemiringan (untuk deteksi Ramp).
  6. `m1..m3_ang_tgt`, `m1..m3_ang_meas`, `m1..m3_vel_meas`: Target vs aktual ketiga modul swerve.
  7. `flags`: Bitmask kejadian (`joy_override`, `ramp_assist`, `estop`, `slave_stale`, `virtual_fence_hit`).

### 5.2 Perekaman `rosbag2` di Laptop (Saat Pengembangan & Latihan)
* Rekam minimal topik inti berikut pada setiap sesi uji lintasan dan makro: `/cmd_vel`, `/wheel/odom`, `/imu/data`, `/odometry/filtered`, `/tf`, `/tf_static`, `/tr/joy_override`, `/tr/gripper/state`, dan `/tr/diag/modules`.
* **Alur Evaluasi**: Putar ulang rekaman (`ros2 bag play`) bersama RViz2 untuk melihat jejak lintasan terhadap peta lapangan $11000 \times 11000\text{ mm}$, mengukur *drift* odometri persegi $1 \times 1\text{ m}$, dan mengidentifikasi *state* makro dengan durasi paling lama.

---

## 6. Konvensi Git & Rilis Firmware

* **Cabang (*Branching*)**: Jaga cabang utama (`main`) selalu dapat dikompilasi dan dikendarai. Kerjakan setiap fitur/tahap di cabang terpisah (misal `feat/kinematics-rep103`, `feat/as5600-hybrid`, `feat/gripper-fsm`).
* **Tag Milestone**: Beri tag rilis pada setiap tahapan stabil (misal `v0.1-drive-reliable`, `v0.2-gripper-interlock`, `v0.3-microros-ekf`, `v1.0-match-freeze`).
* **Pembekuan Pra-Lomba**: Pada fase pembekuan, hentikan penambahan fitur baru; simpan cadangan firmware terkompilasi dan siapkan papan Teensy serta STM32 cadangan yang sudah ter-flash versi rilis yang sama.