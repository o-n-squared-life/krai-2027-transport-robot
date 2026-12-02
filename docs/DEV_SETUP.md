# Panduan Lingkungan Pengembangan, Build & Logging — Swerve TR

Dokumen ini mendefinisikan standar alur kerja pengembangan (*development workflow*), konfigurasi sistem operasi **Arch Linux + Distrobox (ROS 2 Humble)**, build **PlatformIO**, pengujian *native*, serta skema perekaman data (*logging & telemetry*) bagi pengembang dan *coding agents*.

---

<a id="workflow-gsd"></a>
## 0. GSD Core sebagai workflow development

[GSD Core upstream](https://github.com/open-gsd/gsd-core) adalah workflow utama; gunakan versi terpasang dan muat skill entry sebelum bertindak. Mapping ini menunjuk **nama skill Hermes yang terdeteksi**, bukan jaminan alias slash command sama pada setiap agent:

| Intent | Entry skill GSD | Hasil / batas |
| :--- | :--- | :--- |
| Bootstrap proyek baru | `gsd-new-project` | Setelah izin inisialisasi; petakan kontrak docs dan tiket, jangan menebak hardware |
| Tentukan langkah dari state | `gsd-next` / `gsd-progress` | Inspeksi state aktual; jangan mengasumsikan `.planning/` sudah ada |
| Klarifikasi scope | `gsd-discuss-phase` / `gsd-spec-phase` | Scope, dependensi, keputusan terbuka, acceptance criteria |
| Rencanakan | `gsd-plan-phase` | Plan memetakan ID tiket backlog dan gate proyek |
| Implementasi disetujui | `gsd-execute-phase` | Perubahan atomik; domain skills dan izin proyek tetap berlaku |
| Review / verifikasi | `gsd-code-review`, `gsd-verify-work` | Bukti software dan UAT; bukan pengganti bukti bench/lantai/lapangan |
| Dokumentasi | `gsd-docs-update` | Patch preservatif; tidak mengaktifkan `--force`, membuat dokumen generik, atau mengganti spesifikasi tanpa izin |

Inisialisasi GSD telah menghasilkan `.planning/` dan scaffold kontrak repositori
(`shared/`, `config/`, `docs/`, serta direktori target firmware/ROS 2). Itu bukan
bukti firmware atau perilaku fisik sudah tersedia. Konfigurasi global, instalasi,
commit/push/tag/merge, autonomous mode, dan flash tidak otomatis diizinkan oleh
penggunaan GSD. Bila workflow mengharuskan write di luar scope, laporkan
kebutuhan tersebut; jalankan hanya langkah yang diizinkan. OMH dapat membantu
audit/router, tetapi tidak menjadi roadmap/state development kedua. `.planning/`
menyimpan state/plan/evidence; dokumen kontrak aktif di `docs/README.md` tetap
sumber spesifikasi.

<a id="document-ownership"></a>
### Pemilik kontrak dan progressive disclosure

| Pemilik | Substansi normatif / penjelasan |
| :--- | :--- |
| [AGENTS](../AGENTS.md) | Router, scope/izin, hard guardrails dan precedence |
| [SYSTEM](SYSTEM_REFERENCE_AND_GUIDE.md) | Penjelasan arsitektur, matematika swerve, alasan alur makro |
| [ICD](ICD_AND_PROTOCOLS.md) | Wire protocol, satuan/rate, endpoint, QoS, TF ownership |
| [HARDWARE](HARDWARE_MAPPING.md) | Target board, geometri terukur, pin, tanda, status verifikasi fisik |
| [FSM/FMEA](STATE_MACHINE_AND_FMEA.md) | Transisi, interlock, fault, safe state, keputusan keselamatan terbuka |
| [HANDOVER](HANDOVER_AND_FIELD_LOGIC.md) | Geometri lapangan, mirror, footprint/proyeksi, prosedur handover |
| [UX](OPERATOR_UX.md) | Tombol/chord/hold, feedback dan prosedur operator |
| [DECISIONS](DECISIONS.md) | Alasan ADR dan persetujuan perubahan LOCKED |
| DEV_SETUP (dokumen ini) | Prosedur environment/build/tooling dan skema logging |
| [TEST](TEST_AND_CALIBRATION.md) | Metrik lulus, kalibrasi, urutan gate dan evidence |
| [BACKLOG](TASK_BACKLOG.md) | Urutan 22 tiket, dependensi, skill dan gate per tiket |

Ringkasan keselamatan boleh diulang dengan link pemilik; nilai/kontrak detail jangan disalin menjadi sumber kebenaran baru. Konflik internal harus dilaporkan, bukan diselesaikan dengan memilih skill umum. Status dokumen: spesifikasi target kecuali ada evidence implementasi/build/fisik yang ditautkan.

<a id="skill-integration"></a>
### Integrasi custom skills dan saran patch (belum diterapkan)

Empat custom skills di `~/.agents/skills/<nama>/SKILL.md` belum muncul pada katalog Hermes baseline. Loader yang tidak menemukannya harus membaca file eksplisit dan melaporkan fallback. Aktivasi/salin/symlink/ubah `external_dirs` memerlukan izin terpisah; profil lain tidak otomatis aktif. Jika file juga tidak tersedia, laporkan blocker dan gunakan kontrak docs, jangan mengklaim skill termuat.

| Skill | Saran metadata/trigger | Saran isi / batas |
| :--- | :--- | :--- |
| `embedded-realtime-cpp` | Tambahkan `tuning-bridge/`, `drive-encoder/`, `hw-993-code/`; target Teensy 4.1/STM32F103C8 | Perbaiki typo “argparse waktu”; `volatile` bukan sinkronisasi; gunakan snapshot/atomicity dan save/restore interrupt mask sesuai target, bukan enable IRQ tanpa memulihkan status sebelumnya; klaim manifest harus berlabel legacy/target |
| `platformio-build-and-test` | Persempit “test” menjadi firmware/PlatformIO; sertakan proyek uji dan shared config | Build hanya target terdampak; native env baru membutuhkan scope yang diizinkan; docs-only tidak membuat firmware/test; sumber metrik tetap TEST, bukan salinan nilai |
| `swerve-protocol-and-rep103` | Pertahankan trigger kinematika/odometri/REP-103/UART; tambah frame, encoder sign, mirror bila relevan | Rujukan root harus `docs/`; jangan mengunci layout/satuan target dari contoh C++; ICD pemilik versi/checksum; clarify paket valid menonaktifkan tuning |
| `ros2-distrobox-arch` | Konteks robot Arch/Humble/Teensy, bukan semua penggunaan kata “topic” | Ganti “swerve_base hanya menerbitkan /wheel/odom” menjadi larangan TF odom→base_footprint; topik lain tetap wajib; rujuk ICD; pisahkan putus host saat manual vs ROS |
| `nav2-config` (customisasi) | Batasi pada plugin/versi Nav2 yang disebut manifest | Pisahkan parameter DWB dan MPPI; jangan jadikan tabel campuran sebagai konfigurasi Omni siap pakai |
| `wheeled_vehicle` (customisasi) | Jangan menyebut sumber normatif swerve sebelum isi mendukungnya | Model differential/Ackermann/mecanum bukan kinematika swerve tiga modul |

Gripper pneumatik/interlock belum punya custom skill pemilik khusus: saat ini gabungkan embedded + robotics-testing + FSM/HANDOVER/UX; tidak perlu membuat skill baru sebelum pola kerja terbukti. Saran metadata tambahan: kutip description YAML `prowl-durable-knowledge` yang memuat titik dua agar parser YAML standar dapat membacanya. Semua saran di tabel adalah **proposal**, bukan klaim file global sudah diperbaiki.

### Struktur implementasi target (belum tersedia pada baseline)

- `master/`: `src/`, `lib/imu/`, `lib/kinematics/`, `lib/odometry/`, `lib/pid/`, serta target gripper/micro-ROS; Teensy menjalankan joystick, bantuan drive, odometri, SD logger dan makro mandiri.
- `slave/`: `config/config.h`, `lib/pid_tuning/`, `lib/as5600/`; satu firmware Arduino STM32 Core untuk tiga modul, kalibrasi per modul; encoder drive masih transisi pada prototipe.
- `tuning-bridge/`: relay USB↔UART dan `MOD 1|2|3` sementara; `tools/pid-tuner/swerve-pid-tuner.html` dan `tools/pid-tuner/tune.sh` adalah target GUI/helper tuning tanpa bongkar kabel.
- `drive-encoder/` dan `hw-993-code/`: proyek uji drive encoder/sensor magnetik terpisah.
- `ros2_ws/`: target `tr_interfaces`, `tr_description`, `tr_localization`, `tr_navigation`, `tr_gripper`, `tr_mission`; host memakai `micro_ros_agent`, `robot_localization`, Nav2 MPPI Omni, `twist_mux`, RViz2 dan `rosbag2`.

### Tooling: tersedia bukan berarti sudah terverifikasi

Baseline: executable `pio`, `colcon`, `distrobox`, `hermes`, `prowl-agent` ditemukan; ini bukan bukti build. Index Prowl bukan index repo robot; jangan membuat index tanpa izin. Context7 tersedia sebagai tool lookup library; pin versi dari manifest dan cek dokumentasi upstream bila coverage tidak cocok. Server MCP terkonfigurasi belum tentu tool-nya diekspos/sehat pada sesi aktif; layanan nonrobotik tidak perlu dimuat.

Command umum `/cpp-build` (CMake), `/cpp-test` (GoogleTest/CMake), `verification-loop` (contoh npm/TS), dan coverage generik bukan default PlatformIO. Jangan menjalankan auto-stage `git add -A`, auto-commit, flash/unlock/erase, atau hook yang memperluas scope hanya karena command/skill menyarankannya. Tinjau hooks/tooling aktif sebelum operasi development; jangan mematikan proteksi atau mengubah konfigurasi global diam-diam.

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

*Coding agent* wajib memverifikasi kompilasi pada sub-proyek yang disentuh tanpa mengunggah otomatis ke perangkat keras. **Prasyarat**: source dan manifest tersedia di repo baru; jangan build legacy dan mengklaim hasilnya untuk repo ini.

Otoritas perintah tunggal adalah [DEVELOPMENT](DEVELOPMENT.md) §2/§4/§5. Dokumen ini hanya menyebut nama env, bukan menyalin tabel perintah: native CMake/CTest untuk `shared/` + `bench/`; PlatformIO `teensy41`/`teensy41_bench` (`master/`) dan `bluepill_f103c8`/`bluepill_f103c8_bench` (`slave/`); `colcon` untuk `ros2_ws/`. Env produksi sengaja ditolak selama `config/robot.yaml` masih memuat `TBD`. Tidak ada perintah di dokumen ini yang memprogram atau mem-flash board.

ROS: pilih nama container aktual, masuk Bash Distrobox Humble, source `/opt/ros/humble/setup.bash`, build dari root `ros2_ws/` dengan `colcon build --symlink-install`, lalu `colcon test` dan `colcon test-result --verbose`; source overlay hanya jika tersedia. Ini prosedur/template, bukan verifikasi environment saat ini. Hindari Python/colcon host dari venv PlatformIO; ikuti `ros-distrobox-development` untuk isolasi PATH/Python container. Catat working directory, environment, exit code dan blocker. Kriteria ukur: [TEST](TEST_AND_CALIBRATION.md).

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

0. **Gate fisik sebelum flash/tuning**: izin tindakan eksplisit, board/modul teridentifikasi, roda terangkat, E-Stop fisik dalam jangkauan; izin build bukan izin upload.
1. Pastikan STM32 pada modul yang diuji sudah ter-flash `slave/` terbaru dan pin encoder drive/AS5600 sudah diverifikasi.
2. Flash Teensy 4.1 sementara dengan firmware `tuning-bridge/`.
3. Verifikasi ulang stand roda terangkat dan pemutus daya fisik sebelum mengaktifkan output tuning; syarat ini sudah wajib sebelum flash pada langkah 0.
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
