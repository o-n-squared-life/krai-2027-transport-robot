# Spesifikasi Tools Tuning, Kalibrasi & Diagnostik — Swerve TR

Dokumen ini adalah spesifikasi rekayasa bagi *coding agents* untuk membangun, memperluas, dan memelihara seluruh perangkat bantu (*tooling*) tuning parameter, kalibrasi sensor, perancangan lintasan (*path smoothing* & *Pure Pursuit*), pengujian gripper solenoid, serta analisis telemetri bagi **Transporter Robot (TR)** berbasis **3-wheel Swerve Drive**.

Seluruh *tools* pada dokumen ini bersifat **perangkat pengembangan, pit, dan latihan** (wajib dilepas dari lapangan sebelum pertandingan dimulai sesuai **Rule 11.8**), dan **dilarang** menjadi prasyarat agar jalur kritis robot di Teensy 4.1 dapat berjalan.

## 1. Arsitektur & Peta Ekosistem Tooling

Tooling dibagi ke dalam dua jalur koneksi sesuai kondisi operasi di host **Arch Linux + Distrobox (ROS 2 Humble)**:

1. **Jalur Bench / USB Langsung (Tanpa ROS 2)**:

   * Digunakan untuk tuning motor *low-level*, kalibrasi sensor per modul STM32, dan uji cepat di meja.

   * Berjalan melalui browser **Chrome/Chromium/Edge (Web Serial API)** pada host Arch Linux (akun pengguna pada grup `uucp`) terhubung ke `/dev/ttyACM0` via `tuning-bridge/` atau mode diagnostik Teensy.

2. **Jalur ROS 2 / Lapangan (Via `micro_ros_agent` di Distrobox)**:

   * Digunakan untuk tuning parameter *chassis*, odometri, fusi sensor EKF, navigasi *Pure Pursuit* / *Path Smoothing*, pengujian makro gripper, dan rekaman `rosbag2`.

   * Untuk pengujian mandiri tanpa kabel USB (simulasi match $180\text{ detik}$), evaluasi dilakukan secara *offline* melalui pembacaan file log SD card Teensy (`RUN_xxxx.CSV`).

### Ringkasan 5 Modul Tooling Target

| No | Nama Tool | Direktori Target | Basis Teknologi | Fokus Lapisan Parameter | Status | 
| ----- | ----- | ----- | ----- | ----- | ----- | 
| **1** | **Swerve Module Tuner & Calibration Suite** | `tools/pid-tuner/` | Single-file HTML (Web Serial) + `tuning-bridge/` | Lapis 1: STM32 PID Steering/Drive, AS5600, Feedforward ($k_S, k_V, k_A$) | **Sudah ada dasar** (perlu ekstensi) | 
| **2** | **Chassis, Odometry & Live Parameter Tuner** | `ros2_ws/` & `tools/param-tuner/` | ROS 2 Parameter / `rqt` / Web Dashboard ringan | Lapis 2 & 3: Heading Hold, Slew Rate, Ramp $k_G$, Geometri, EKF | **Baru** | 
| **3** | **Robocon 2027 Path & Pure Pursuit Designer** | `tools/path-designer/` | Single-file HTML Canvas 2D (offline) | Lapis 4: Waypoint, Path Smoothing, Velocity Profile, Pure Pursuit, Pagar Virtual | **Baru** | 
| **4** | **Gripper Solenoid & Interlock Tester** | `tools/gripper-tester/` atau Panel ROS 2 | Web Serial / ROS 2 Action Client | Lapis 5: Timer Pneumatik, Debounce Sensor, Uji Interlock Aturan | **Baru** | 
| **5** | **Telemetry & Match Cycle Analyzer** | `tools/log-analyzer/` + Profile PlotJuggler/RViz2 | Single-file HTML / CLI Python + PlotJuggler | Analisis pasca-run SD Card (`RUN_xxxx.CSV`) & `rosbag2` ($180\text{ s}$) | **Baru** | 

## 2. Spesifikasi Tool 1: Ekstensi Swerve Module Tuner (`tools/pid-tuner/`)

Repositori sudah memiliki `tools/pid-tuner/swerve-pid-tuner.html` (Web Serial), `tuning-bridge/` (relay `MOD 1|2|3`), dan `slave/lib/pid_tuning/pid_tuning.h` (parser hybrid `0xAA` vs ASCII `SET`/`TGT`/`TEL`/`GET`/`STOP`/`RUN`). *Coding agent* wajib **memperluas alat ini tanpa merusak protokol yang sudah berjalan**.

### 2.1 Fitur Baru yang Wajib Ditambahkan

1. **Wizard Kalibrasi AS5600 & Mode Hybrid**:

   * Menampilkan pembacaan sudut mentah AS5600 ($0^\circ\text{--}360^\circ$), sudut setelah offset, status kesehatan magnet (*magnet detected*, terlalu lemah/kuat, nilai AGC), dan perbandingan langsung dengan sudut encoder kuadratur.

   * Tombol **"Set Zero (**$0^\circ$**)"** per modul (`MOD 1`, `MOD 2`, `MOD 3`): setelah pengguna meluruskan roda sejajar sumbu $+X$ dengan mistar, tool langsung menghitung dan menyimpan nilai `STEER_ZERO_DEG` untuk modul tersebut.

   * Indikator status bus `I2C2` (`PB10`/`PB11`) dan penghitung *event I2C recovery* untuk mendeteksi gangguan EMI motor sedini mungkin.

2. **Wizard Uji Arah Motor & Encoder (Kepatuhan REP-103)**:

   * Mode *jog* berkecepatan sangat rendah (durasi pulsa terbatas, hanya aktif saat tombol ditahan) untuk memverifikasi secara visual pada roda terangkat:

     * Perintah steering positif memutar poros **CCW** dilihat dari atas.

     * Perintah drive positif saat steering $0^\circ$ mendorong ke arah $+X$ dan menambah tick encoder drive ke arah positif.

   * Menghasilkan rekomendasi konstanta tanda (`+1` atau `-1`) per modul.

3. **Alat Karakterisasi Feedforward Otomatis (**$k_S, k_V, k_A$**)**:

   * Menjalankan sapuan bertahap (*step sweep* PWM dari rendah ke tinggi dalam dua arah) lalu mencatat kecepatan tunak ($\text{rps}$) terukur dari encoder drive.

   * Melakukan regresi linear otomatis di browser untuk menampilkan grafik PWM vs $\text{rps}$ dan merekomendasikan nilai awal $k_S$ (gesekan statis / *deadband*), $k_V$ (kemiringan *velocity feedforward*), serta estimasi $k_A$ (akselerasi) sebelum pengguna menyetel $K_p$ dan $K_i$.

4. **Deteksi Kualitas Respons & Ekspor Siap Pakai**:

   * Pertahankan metrik *step response* (*rise time*, *overshoot*, *settling time*, *steady-state error*, deteksi *hunting* PWM) dan bantuan Ziegler-Nichols.

   * Tambahkan tombol **"Export Config `config.h`"** yang menyalin blok konstanta kalibrasi per modul (`MOD 1/2/3`) agar tinggal ditempel ke `slave/config/config.h` tanpa salah ketik.

### 2.2 Perluasan Protokol Teks ASCII (`slave/lib/pid_tuning/`)

Seluruh perintah tambahan tetap menggunakan baris teks ASCII berakhiran `LF` dan tunduk pada *failsafe* bahwa byte biner `0xAA` langsung menghentikan mode tuning:

* `DIAG` — Meminta ringkasan status sensor (`AS5600` mentah, status magnet, tick kuadratur, tick drive, penghitung error I2C).

* `ZERO` — Mengembalikan offset nol sudut steering saat ini.

* `JOG <S|D> <pwm> <ms>` — Pulsa motor aman berdurasi pendek (dibatasi maksimum di firmware, misalnya $\le 300\text{ ms}$) untuk cek arah.

* `SWEEP <D> <pwm_min> <pwm_max> <step>` — Menjalankan sapuan karakterisasi feedforward dengan batas keselamatan otomatis.

## 3. Spesifikasi Tool 2: Chassis, Odometry & Live Parameter Tuner

Digunakan saat Teensy sudah menjalankan firmware **`master/`** dan terhubung ke laptop Distrobox ROS 2 Humble (atau via kanal diagnostik serial) untuk menuning parameter Lapis 2 dan Lapis 3 secara *real-time* di lantai latihan.

### 3.1 Panel Tuning Dinamika Chassis (Lapis 2)

* **Heading Hold & Snap-to-Angle**: Pengubah langsung $K_p, K_i, K_d$ *yaw* beserta grafik target sudut vs sudut aktual IMU `BNO055` untuk tes jalan lurus $3\text{ m}$ dan putar $360^\circ$.

* **Profil Beban (*Load-Aware Dynamics*)**: Dua tab parameter terpisah—**Profil Kosong** dan **Profil Bawa Blok / Ramp**—untuk mengatur batas *2D Vector Slew Rate* ($a_{\max}$), *jerk*, dan kecepatan maksimum.

* **Tuning Tanjakan Ramp (**$9.7^\circ$**)**: Slider *live* untuk *Gravity Feedforward* ($k_G$) dengan pembacaan langsung sudut *pitch* IMU dan kecepatan aktual saat naik/turun Ramp.

* **Parameter Anti-Ambiguitas & Ergonomi**: Slider untuk batas histeresis flip $180^\circ$ (misal $90^\circ\text{--}100^\circ$), ambang kecepatan *Hold Last Angle*, *deadzone* joystick, dan visualisasi kurva *expo*.

### 3.2 Asisten Kalibrasi Odometri & EKF (Lapis 3)

* **Kalkulator Diameter Roda Efektif (**$D_{\text{wheel}}$**)**: Pengguna menekan tombol *Start*, mendorong robot lurus tepat sejauh jarak acuan (misal $3000\text{ mm}$), lalu menekan *Stop*; tool membaca selisih tick kumulatif 3 modul (`0xBB`) dan otomatis menghitung $D_{\text{wheel}}$ efektif.

* **Monitor *Slip Residual* 3 Roda**: Menampilkan selisih kecepatan ekspektasi vs terukur tiap modul secara langsung beserta perbandingan $\omega_z$ odometri terhadap giroskop IMU `BNO055` untuk menyetel ambang batas deteksi slip.

* **Asisten Kovarians EKF**: Menyediakan antarmuka penyesuaian parameter kovarians `/wheel/odom` dan `/imu/data` untuk `robot_localization`, lengkap dengan tombol simpan ke file YAML konfigurasi ROS 2 dan ekspor ringkasan ke `params.h` Teensy.

## 4. Spesifikasi Tool 3: Robocon 2027 Path & Pure Pursuit Designer (`tools/path-designer/`)

Tool visual 2D *offline* (berbentuk **single-file HTML** ringan agar bisa dibuka langsung di browser tanpa instalasi dependensi berat) yang merender lapangan resmi **ABU Robocon 2027 V1.1** ($11000 \times 11000\text{ mm}$) secara presisi untuk merancang, mensimulasikan, dan mengekspor rute makro sebelum diuji di lantai.

### 4.1 Peta Lapangan & Simulasi Aturan Bawaan

* Merender seluruh zona resmi sesuai Appendix V1.1: Start/Retry Zone, Storage Area, Koridor Barat ($1500\text{ mm}$), Ramp ($3500 \times 1000\text{ mm}$, $z = 600\text{ mm}$), Tangga, Transfer Area ($1000 \times 1000\text{ mm}$), Dinding L1, $12$ sel Grid Sky Block ($5 \times 5$), dan Mustika Pillar.

* **Toggle Cermin Sisi Tim (`RED`** $\leftrightarrow$ **`BLUE`)**: Secara instan memvalidasi transformasi cermin $x' = 11000 - x$ dan $\theta' = 180^\circ - \theta$ pada seluruh lintasan.

### 4.2 Fitur Perancangan Lintasan, Smoothing & Simulasi

1. **Editor Waypoint & *Path Smoothing***:

   * Pengguna menaruh dan menggeser titik bantu rute (*E-Trip*, *S-Trip*, *Mustika Trip*) beserta target sudut hadap $\theta_{\text{ref}}$ independen (khas swerve holonomik).

   * Pilihan metode penghalusan per segmen: **Corner Fillet** atau **Quintic/Cubic Spline** dengan slider radius/bobot *smoothing*.

   * **Pengunci Segmen Lurus Ramp**: Secara otomatis mengunci segmen di dalam zona Ramp ($x \in [1500, 2500]\text{ mm},\; y \in [4700, 8200]\text{ mm}$ sisi Merah) menjadi garis lurus murni agar tidak terjadi *overshoot* keluar tepi tanpa pagar.

2. **Generator *Velocity Profile* (*Forward-Backward Pass*)**:

   * Masukan parameter: $v_{\text{cruise}}$, $a_{\max}$, $d_{\max}$, dan batas percepatan lateral $a_{\text{lat,max}}$.

   * Menampilkan grafik kecepatan $v(s)$, kelengkungan $\kappa(s)$, dan estimasi total durasi tempuh tiap perjalanan terhadap anggaran waktu match $180\text{ detik}$.

3. **Pemeriksa Tabrakan *Footprint* Dinamis & Pagar Virtual**:

   * Memutar animasi poligon *footprint* (`COMPACT`, `CARRY_BLOCKS`, `EXTENDED`) sepanjang jalur.

   * Memberi sorotan merah otomatis apabila ada proyeksi vertikal sudut robot yang menyentuh pagar Koridor Barat, keluar tepi Ramp, atau melanggar batas Transfer Area ($x > 2500\text{ mm}$ sisi Merah / $x < 8500\text{ mm}$ sisi Biru).

4. **Simulator *Holonomic Pure Pursuit* & *Event Markers***:

   * Memvisualisasikan lingkaran *lookahead* adaptif ($L_d = \text{clamp}(k_v \cdot v, L_{\min}, L_{\max})$), titik kejar aktif, titik transisi ke *Go-To-Pose PID* di ujung jalur, serta penanda **Event Markers** (misal titik jarak $400\text{ mm}$ untuk *pre-open* gripper solenoid).

5. **Ekspor Dual-Target**:

   * **Ekspor Tabel Sampel Teensy** (array titik tiap $\Delta s = 50\text{ mm}$ berisi $\{x, y, \theta_{\text{ref}}, v_{\text{ref}}, \kappa, \text{event}\}$) untuk jalur *Standalone-First*.

   * **Ekspor YAML Waypoint ROS 2 / Nav2** agar jalur di Teensy dan ROS 2 selalu identik.

## 5. Spesifikasi Tool 4: Gripper Solenoid & Interlock Tester

Karena gripper menggunakan aktuator **solenoid/pneumatik** yang dikendalikan Teensy `master/`, tuning berfokus pada **ketepatan waktu (*timing*), keandalan mekanik, dan pembuktian interlock aturan**, bukan PID.

### 5.1 Kemampuan Utama

* **Uji Kanal Individual (Manual Bench)**: Menguji tiap katup (`GRIP_CLOSE`, `GRIP_OPEN`, `LIFT_UP`, `LIFT_DOWN`, `MUSTIKA_ACT`) secara terpisah dengan tampilan langsung status sensor (`PIN_SNS_BLOCK_DETECT`, `PIN_SNS_LIFT_TOP`, `PIN_ESTOP_SENSE`).

* **Tuning Timer Non-Blocking**: Penyetelan langsung `t_prep`, `t_grip`, `t_lift`, durasi pulsa *double solenoid*, waktu *debounce* sensor, durasi tahan konfirmasi Mustika (`t_handover_hold`, default $300\text{ ms}$), dan batas *timeout* tiap state.

* **Runner Uji Ketahanan Siklus (*Cycle Stress-Test*)**: Menjalankan $N$ siklus ambil–angkat–tahan–lepas secara berulang dengan tombol darurat instan, sambil menghitung otomatis rasio keberhasilan (misal $20/20$) dan rata-rata waktu siklus dalam milidetik.

* **Panel Verifikasi Interlock Robocon 2027**: Tombol uji simulasi untuk membuktikan firmware menolak pengambilan blok ke-4, menolak pencampuran blok + Mustika, mempertahankan blok saat `RETRY_HOLD`, dan mereset status Mustika saat Retry.

## 6. Spesifikasi Tool 5: Telemetry Dashboard & Match Cycle Analyzer

Berfungsi mengubah data mentah dari uji lapangan menjadi angka konkret untuk memangkas waktu siklus dan melacak sumber *drift* atau kegagalan.

### 6.1 Profil Real-Time ROS 2 (Laptop Distrobox)

*Coding agent* wajib menyiapkan file konfigurasi *layout* siap pakai untuk **PlotJuggler** dan **RViz2** di dalam `ros2_ws/` dengan 4 tab baku:

1. **Tab Swerve Health**: Target vs aktual sudut steering dan kecepatan drive Modul 1–3, plus indikator bit `stale` dan `as5600_ok`.

2. **Tab Odometry & Slip**: Lintasan 2D `/wheel/odom` vs `/odometry/filtered`, grafik *3-wheel slip residual*, serta perbandingan $\omega_z$ roda vs IMU.

3. **Tab Ramp & Chassis**: Sudut *pitch* IMU, status `RAMP_ASSIST`, output *gravity feedforward* $k_G$, dan *heading hold error*.

4. **Tab Mission & Gripper**: Transisi `sys_state`, `grip_state`, `block_count`, `joy_override`, dan kejadian `virtual_fence_hit`.

### 6.2 Offline SD Card Log Analyzer (`tools/log-analyzer/`)

Dirancang khusus untuk membedah file `RUN_xxxx.CSV` yang direkam Teensy 4.1 saat bertanding **tanpa laptop**:

* **Pemecah Waktu Siklus (*Bottleneck Profiler*)**: Menghitung total durasi dan persentase waktu yang dihabiskan di setiap state (`MANUAL_DRIVE`, `MACRO_AUTO`, `RAMP_ASSIST`, `GRAB`, `RELEASE`, `RETRY_HOLD`) agar tim langsung melihat tahapan mana yang paling memakan waktu dari $180\text{ detik}$.

* **Overlay Jejak 2D di Peta Lapangan**: Memplot koordinat `(odom_x, odom_y)` di atas gambar peta Robocon 2027 V1.1 untuk melihat secara visual apakah robot menyerempet Koridor Barat, miring di Ramp, atau berhenti terlalu jauh dari Transfer Area.

* **Detektor Anomali Otomatis**: Menandai seluruh stempel waktu kemunculan flag `slave_stale`, `virtual_fence_hit`, `estop`, `as5600_recovery`, atau lonjakan error tracking di luar toleransi.

## 7. Registri Parameter Terpusat (*Single Source of Truth*)

*Coding agent* **dilarang keras menanam angka ajaib (*hardcoded magic numbers*)** di dalam logika kontrol. Seluruh parameter yang dapat dituning wajib dikelompokkan dalam berkas konfigurasi terpusat per target (`slave/config/config.h`, `master/config/params.h`, dan `ros2_ws/.../config/*.yaml`) mengikuti tabel registri berikut:

| Lapis | Grup Parameter | Nama Parameter Logis | Satuan | Penyimpanan Target | Tool Penyetel | 
| ----- | ----- | ----- | ----- | ----- | ----- | 
| **1 (Slave)** | Steering PID ($500\text{ Hz}$) | `STEER_KP`, `STEER_KI`, `STEER_KD`, `STEER_KF`, `STEER_IMAX`, `PWM_MIN_MOVE` (per Mod 1–3) | PWM / deg, s | `slave/config/config.h` | Tool 1 (PID Tuner) | 
| **1 (Slave)** | Drive PID ($100\text{ Hz}$) | `DRIVE_KS`, `DRIVE_KV`, `DRIVE_KA`, `DRIVE_KP`, `DRIVE_KI`, `DRIVE_LPF_ALPHA` (per Mod 1–3) | PWM, rps | `slave/config/config.h` | Tool 1 (Sweep + PID Tuner) | 
| **1 (Slave)** | Kalibrasi Sensor & Safety | `STEER_ZERO_DEG`, `STEER_SIGN`, `DRIVE_SIGN`, `DRIVE_TICKS_PER_REV`, `DRIVE_CMD_TIMEOUT_MS` | deg, tick, ms | `slave/config/config.h` | Tool 1 (Zero & Jog Wizard) | 
| **2 (Master)** | Heading & Dinamika Swerve | `YAW_KP`, `YAW_KI`, `YAW_KD`, `SLEW_ACCEL_EMPTY`, `SLEW_ACCEL_LOAD`, `RAMP_KG`, `FLIP_HYST_DEG`, `HOLD_VEL_MIN` | $\text{rad/s}$, $\text{m/s}^2$, deg | `master/config/params.h` | Tool 2 (Chassis Tuner) | 
| **2 (Master)** | Ergonomi Joystick | `JOY_DEADZONE`, `JOY_EXPO`, `SPEED_SCALE_SLOW`, `SPEED_SCALE_FAST` | rasio / raw | `master/config/params.h` | Tool 2 & Uji Operator | 
| **3 (Odom/EKF)** | Geometri & Anti-Slip | `WHEEL_DIAMETER_EFF`, `MOD_RX[3]`, `MOD_RY[3]`, `SLIP_RESIDUAL_THRESH`, `RAMP_PITCH_COS` | m, $\text{m/s}$ | `master/config/params.h` & YAML | Tool 2 (Odom Calibrator) | 
| **3 (Odom/EKF)** | Fusi Sensor ROS 2 | Matriks kovarians `/wheel/odom` & `/imu/data`, frekuensi EKF ($50\text{ Hz}$) | $\text{m}^2, \text{rad}^2$ | `tr_localization/config/ekf.yaml` | Tool 2 + PlotJuggler | 
| **4 (Navigasi)** | Path & Pure Pursuit | `PP_LD_MIN`, `PP_LD_MAX`, `PP_KV`, `SMOOTH_FILLET_R`, `A_LAT_MAX`, `GTP_KP_XY`, `GTP_TOL_MM`, `FENCE_MARGIN_MM` | m, $\text{m/s}^2$, mm | `master/config/params.h` & YAML | Tool 3 (Path Designer) | 
| **5 (Gripper)** | Timing Pneumatik & Makro | `T_PREP_MS`, `T_GRIP_MS`, `T_LIFT_MS`, `T_SOL_PULSE_MS`, `T_DEBOUNCE_MS`, `T_HANDOVER_HOLD_MS`, `STATE_TIMEOUT_MS` | ms | `master/config/params.h` | Tool 4 (Gripper Tester) | 

## 8. Batasan Teknis & Standar Kualitas Tooling bagi Coding Agents

1. **Keselamatan Wajib pada Setiap Tool Penggerak Aktuator**:

   * Setiap GUI yang dapat menggerakkan motor atau solenoid wajib memiliki tombol **`STOP` mencolok** + pintasan tombol **`Esc`**, serta label peringatan jelas bahwa *software STOP* **bukan pengganti tombol E-Stop fisik (Rule 12.2)**.

   * Wajib menyediakan **Mode Simulator / Dry-Run** (seperti pada `swerve-pid-tuner.html`) agar tampilan dan parser bisa diuji di PC sebelum tersambung ke hardware asli.

2. **Nol Beban pada Loop Real-Time Saat Tidak Dipakai**:

   * Fitur telemetri atau *live tuning* di `master/` dan `slave/` wajib non-blocking, memiliki batas *bandwidth* terkontrol, dan **mati secara default** saat robot dihidupkan normal di lapangan.

3. **Arsitektur Tool Ringan & Portabel (Arch Linux Friendly)**:

   * Untuk tool berbasis antarmuka grafis di `tools/` (PID Tuner, Path Designer, Log Analyzer), utamakan **single-file HTML/CSS/JS tanpa *build chain* berat (`node_modules` tidak diperlukan)** agar dapat langsung dibuka di Chrome/Chromium di pit lomba tanpa koneksi internet.

   * Untuk skrip analisis atau *converter* batch, gunakan Python 3 standar (atau `rclpy` di dalam Distrobox ROS 2 Humble).

4. **Satu Alur Persistensi Parameter (*No Lost Gains*)**:

   * Perubahan parameter secara *live* di RAM wajib selalu disertai fungsi **Ekspor** (ke format konstanta C++ atau file YAML) agar hasil tuning berjam-jam di lapangan tidak hilang ketika robot dimatikan.

## 9. Urutan Prioritas Pembangunan Tools (Selaras `docs/TASK_BACKLOG.md`)

*Coding agent* wajib membangun *tools* mengikuti kesiapan subsistem robot agar waktu tidak terbuang membuat alat untuk fitur yang belum ada:

1. **Prioritas 1 (Selaras Fase 1)**: Ekstensi **Tool 1 (`tools/pid-tuner/`)** — tambahkan Wizard AS5600/Zero, Cek Arah REP-103, Karakterisasi Feedforward ($k_S, k_V$), dan Ekspor `config.h`.

2. **Prioritas 2 (Selaras Fase 2)**: Bangun **Tool 4 (Gripper Solenoid Tester)** dan **Tool 5B (SD Card Log Analyzer)** agar uji ketahanan gripper 20 siklus dan tuning *heading hold*/*slew rate* di Teensy langsung berbasis data.

3. **Prioritas 3 (Selaras Fase 3)**: Bangun **Tool 2 (Chassis & Odometry Calibrator)** serta **Tool 5A (Profil PlotJuggler & RViz2)** bersamaan dengan aktifnya koneksi micro-ROS dan EKF di Distrobox.

4. **Prioritas 4 (Selaras Fase 4–5)**: Bangun **Tool 3 (Robocon 2027 Path & Pure Pursuit Designer)** untuk merancang, menguji tabrakan *footprint* dinamis, dan mengekspor rute *E-Trip*, *S-Trip*, dan *Mustika Trip*.