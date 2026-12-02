# Interface Control Document (ICD) & Protokol Komunikasi — Swerve TR

**Status**: spesifikasi target repo implementasi baru; bukan bukti fitur sudah tersedia atau teruji. [Router/GSD](../AGENTS.md) menentukan workflow; [pemilik kontrak](DEV_SETUP.md#document-ownership) menentukan detail yang dibaca sesuai tugas. Semua placeholder fisik tetap **BELUM TERVERIFIKASI** sampai ada hasil ukur.

Dokumen ini mengunci seluruh kontrak pertukaran data pada tiga batas komunikasi utama **Transporter Robot (TR)**:
1. **Master (Teensy 4.1) $\leftrightarrow$ 3 Unit Slave (STM32)** melalui jalur UART.
2. **Host ROS 2 (Laptop Distrobox / SBC masa depan) $\leftrightarrow$ Teensy 4.1 (`swerve_base`)** melalui USB Serial micro-ROS.
3. **Alur Internal ROS 2** antar-node lokalisasi, navigasi, gripper, dan orkestrator makro.

Seluruh *coding agents* wajib mematuhi format data, satuan, frekuensi, dan profil QoS pada dokumen ini agar modul yang dikembangkan terpisah selalu kompatibel.

---

## 1. Topologi Komunikasi Sistem

```text
+-----------------------------------+       USB Serial (micro-ROS)       +-----------------------------------+
|      HOST ROS 2 (Laptop / SBC)    | <================================> |      MASTER (Teensy 4.1)          |
|  - micro_ros_agent                |     /dev/ttyACM0 (115200+ baud)    |  - Node micro-ROS: swerve_base    |
|  - robot_localization (EKF)       |                                    |  - USB Host: Joystick (prioritas) |
|  - Nav2 MPPI Omni + twist_mux     |                                    |  - I2C: IMU BNO055                |
|  - tr_gripper + tr_mission        |                                    |  - GPIO: Gripper Solenoid + EStop |
+-----------------------------------+                                    +--------+--------+--------+--------+
                                                                                  |        |        |
                                                                            Serial5    Serial4    Serial3
                                                                             (UART)     (UART)     (UART)
                                                                                  |        |        |
                                                                            +-----v--+ +---v----+ +-v------+
                                                                            | STM32  | | STM32  | | STM32  |
                                                                            | Mod 1  | | Mod 2  | | Mod 3  |
                                                                            +--------+ +--------+ +--------+
```

**Aturan Kemandirian Jalur Kritis**: Koneksi USB Serial ke Host ROS 2 bersifat opsional saat operasi lapangan. Apabila kabel USB dicabut atau `micro_ros_agent` berhenti, Teensy tetap menjalankan jalur `Joystick -> Kinematika -> UART 3x STM32` dan `Joystick -> FSM Gripper Solenoid` tanpa jeda maupun *hang*.

---

## 2. Protokol UART: Master (Teensy 4.1) $\leftrightarrow$ Slave (STM32)

### 2.1 Parameter Lapisan Fisik
* **Antarmuka**: UART asinkron ($8\text{ data bit}$, *no parity*, $1\text{ stop bit}$ / 8N1), level tegangan logika $3.3\text{ V}$.
* **Baud Rate**: $460800\text{ bps}$ adalah default; $115200\text{ bps}$ hanya fallback bring-up sampai ada bukti error-rate kabel. Baud adalah nilai konfigurasi (`protocol.baud`), bukan konstanta protokol.
* **Header Bersama**: Satu berkas `shared/include/tr/protocol.hpp` menjadi satu-satunya sumber layout frame untuk `master/`, `slave/`, bench, dan tooling.

### 2.2 Satu Parser Biner di Slave
Jalur `Serial1` (`PB6`/`PB7`) pada setiap STM32 memiliki **satu** framing. Tidak ada mode teks kedua dan tidak ada framing cadangan:

1. Frame dimulai dengan SOF `0xAA`, versi `1`, header 13 byte, payload 0–64 byte, trailer CRC-16/CCITT-FALSE, maksimum 79 byte.
2. Urutan klasifikasi parser: SOF $ightarrow$ batas panjang header $ightarrow$ frame lengkap $ightarrow$ CRC $ightarrow$ versi $ightarrow$ tipe $ightarrow$ alamat. Frame dengan CRC salah tidak pernah menghasilkan balasan (identitas tidak dipercaya).
3. Tuning, kalibrasi, dan diagnostik memakai frame `kParameterGet`/`kParameterSet`/`kParameterValue` + `kAck`/`kNack` + `kDiagnostic`, bukan baris teks. Detail layout: `docs/PROTOCOL.md`.
4. Parser non-blocking dan tanpa alokasi; resinkronisasi terjadi pada SOF berikutnya.

### 2.3 Paket Perintah Modul (`Master` $\rightarrow$ `Slave`: `kModuleCommand`)

| Offset | Nama Field | Tipe Data | Satuan | Keterangan |
| :--- | :--- | :--- | :--- | :--- |
| 0 | `steer` | `int16` | $1\times10^{-4}\text{ rad}$ | Target sudut steering, dibungkus ke $(-\pi, \pi]$, clamp $\pm 31415$ count. |
| 2 | `velocity` | `int16` | $1\times10^{-3}\text{ m/s}$ | Target kecepatan roda dalam satuan SI. |
| 4 | `ttl` | `uint16` | ms | Durasi validitas sejak diterima; `0` tidak valid. |
| 6 | `mode` | `uint8` | — | `0` idle, `1` velocity; nilai lain ditolak `kNack(kRange)`. |
| 7 | `flags` | `uint8` | — | bit0 `enable`, bit1 `brake`, bit2 `clear-fault`, bit3 `clamped`; bit4–7 wajib 0. |

Payload tetap 8 byte. Tidak ada `float32` di wire, baik sekarang maupun target; nilai SI dikonversi di batas dengan `shared/include/tr/quantize.hpp`.

### 2.4 Paket Umpan Balik Modul (`Slave` $\rightarrow$ `Master`: `kModuleFeedback`)

| Offset | Nama Field | Tipe Data | Satuan | Keterangan |
| :--- | :--- | :--- | :--- | :--- |
| 0 | `steer` | `int16` | $1\times10^{-4}\text{ rad}$ | Sudut steering terukur pada domain yang sama dengan perintah. |
| 2 | `velocity` | `int16` | $1\times10^{-3}\text{ m/s}$ | Kecepatan roda terfilter. |
| 4 | `ticks` | `int32` | tick | Tick kumulatif bertanda; delta dihitung wrap-safe. |
| 8 | `quality` | `uint16` | bitmask | bit0–4 kesehatan sensor/estimator, bit5 `command_clamped`, bit6 `stale`, bit7 `watchdog_tripped`. |
| 10 | `fault` | `uint8` | — | `0` none, `255` unknown; 1–254 dicadangkan per fase. |
| 11 | `homing` | `uint8` | — | `0` unknown, `1` waiting-absolute, `2` ready, `3` encoder-only, `4` AS5600-only, `5` fault. |

Payload tetap 12 byte. Semua nilai adalah bilangan bulat terkuantisasi; tidak ada `0xBB`, tidak ada CRC-8, dan tidak ada frame terpisah untuk feedback.

### 2.5 Tuning dan Kalibrasi Tanpa Protokol Kedua
Tidak ada protokol teks. Tuning memakai frame yang sama:
* `kParameterSet` (8 byte: `uint16 id`, `int32 value`, `uint8 flags`, `uint8 reserved`) untuk menulis gain/setpoint yang terdaftar di `shared/include/tr/parameters.hpp`.
* `kParameterValue` (12 byte: `id`, `flags`, `reserved`, `int32 applied`, `int32 requested`) mengembalikan nilai yang benar-benar berlaku, lalu `kAck` mengorelasikan permintaan lewat sequence.
* `kDiagnostic` (2/18/6 byte: request / counters / parameter activity) menggantikan baris telemetri teks `T,...`.
* `tuning-bridge/` dan `tools/pid-tuner/` tetap boleh memilih jalur UART modul (`MOD 1|2|3`), tetapi isi jalur tersebut tetap frame biner di atas.

### 2.6 Kontrak Watchdog UART
* Nilai berlaku dari `config/robot.yaml`: `protocol.command_timeout_ms = 120 ms` (watchdog terima di slave) dan `protocol.feedback_timeout_ms = 150 ms` (penandaan stale di master). Batas schema: 100–150 dan 100–200.
* Jika tidak ada frame `kModuleCommand` valid dalam `command_timeout_ms`, STM32 mengenolkan output drive, **mempertahankan** sudut steering terakhir, dan menaikkan `watchdog_tripped` serta bit `stale`.
* Latch hanya dilepas oleh frame valid berikutnya yang membawa `enable` **dan** `clear-fault`; frame valid tanpa keduanya tidak memulihkan gerak.

---

## 3. Kontrak Antarmuka ROS 2 & micro-ROS

### 3.1 Spesifikasi Transport & Lingkungan Host
* **Distro ROS 2**: ROS 2 Humble (berjalan di dalam Distrobox pada host Arch Linux; siap dipindahkan tanpa perubahan ke SBC Ubuntu 22.04 + ROS 2 Humble).
* **Transport micro-ROS**: USB Serial (`Serial` pada Teensy 4.1) menuju `micro_ros_agent` pada `/dev/ttyACM0`.
* **Izin Akses Host Arch**: Pengguna wajib tergabung pada grup `uucp` dan perangkat `/dev/ttyACM0` diteruskan ke container Distrobox.
* **Nama Node Embedded**: `swerve_base`.
* **Aturan Reconnect**: Firmware micro-ROS di Teensy wajib memakai pola *ping-agent state machine* (`WAITING_AGENT -> AGENT_AVAILABLE -> AGENT_CONNECTED -> AGENT_DISCONNECTED`) agar Teensy bisa menyambung ulang secara otomatis jika laptop dicabut-pasang tanpa me-restart robot dan tanpa memblokir loop joystick.

### 3.2 Matriks Topik ROS 2 & Profil QoS

Pemilihan *Quality of Service* (QoS) wajib konsisten agar tidak terjadi ketidakcocokan *publisher–subscriber* antara micro-ROS dan node ROS 2 standar:

| Topik | Tipe Pesan ROS 2 | Arah | Rate | Profil QoS | Catatan & Muatan Data |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `twist_mux` $\rightarrow$ Teensy | $50\text{ Hz}$ | Best Effort, Keep Last (1) | Memakai `linear.x`, `linear.y`, `angular.z` (REP-103). Diabaikan Teensy jika `/tr/joy_override` aktif. |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | Teensy $\rightarrow$ EKF | $50\text{ Hz}$ | Sensor Data (Best Effort) | `frame_id: "odom"`, `child_frame_id: "base_footprint"`. Menyertakan matriks kovarians posisi dan kecepatan. |
| `/imu/data` | `sensor_msgs/msg/Imu` | Teensy $\rightarrow$ EKF & Ramp | $50\text{--}100\text{ Hz}$ | Sensor Data (Best Effort) | Orientasi kuaternion (dari BNO055) dan `angular_velocity.z` beserta kovarians. |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF $\rightarrow$ Nav2 & Mission | $50\text{ Hz}$ | Reliable, Keep Last (5) | Estimasi pose & twist final 2D untuk perencanaan jalur dan pagar virtual. |
| `/tr/joy_override` | `std_msgs/msg/Bool` | Teensy $\rightarrow$ Mission & Nav2 | $50\text{ Hz}$ | Reliable, Keep Last (1) | `true` ketika operator menggerakkan stick keluar *deadzone* pada USB Host Teensy. |
| `/tr/estop_state` | `std_msgs/msg/Bool` | Teensy $\rightarrow$ Semua Node | $20\text{ Hz}$ | Reliable, Transient Local | `true` ketika tombol E-Stop fisik sedang tertekan/aktif. |
| `/tr/gripper/cmd` | `tr_interfaces/msg/GripperCmd` | `tr_gripper` $\rightarrow$ Teensy | Event | Reliable, Keep Last (5) | Kode perintah aksi gripper, tipe objek (`EARTH`/`SKY`/`MUSTIKA`), dan ID transaksi. |
| `/tr/gripper/state` | `tr_interfaces/msg/GripperState` | Teensy $\rightarrow$ `tr_gripper` | $20\text{ Hz}$ | Reliable, Keep Last (1) | State FSM aktif, bitmask status katup solenoid, `block_count` ($0\text{--}3$), `has_mustika`, dan kode error. |
| `/tr/diag/modules` | `tr_interfaces/msg/SwerveStatus` | Teensy $\rightarrow$ Diagnostik | $10\text{--}20\text{ Hz}$ | Best Effort, Keep Last (1) | Sudut target vs aktual, kecepatan, status *stale*, dan status AS5600 tiap modul 1–3. |

### 3.3 Kontrak Action & Service (Sisi Host ROS 2)

| Nama Endpoint | Jenis | Tujuan & Perilaku |
| :--- | :--- | :--- |
| `/navigate_to_pose` | Action (Nav2) | Menjalankan navigasi holonomik menuju pose target lapangan. Mendukung pembatalan instan (*preempt*) saat `/tr/joy_override` menjadi `true`. |
| `/tr/gripper/execute` | Action (`tr_interfaces`) | Membungkus perintah ke `/tr/gripper/cmd`, memantau `/tr/gripper/state` hingga state target tercapai atau *timeout*, lalu melaporkan `SUCCEEDED` / `ABORTED`. |
| `/tr/mission/run_macro` | Action (`tr_interfaces`) | Menjalankan orkestrasi makro (`E_TRIP`, `S_TRIP`, `MUSTIKA_TRIP`, `RETURN_START`) dengan menggabungkan Nav2 dan `/tr/gripper/execute`. |
| `/tr/field/set_side` | Service (`tr_interfaces`) | Menetapkan sisi tim (`RED` atau `BLUE`), otomatis mencerminkan seluruh waypoint lapangan ($x' = 11000 - x$) dan pagar virtual. |
| `/tr/mission/trigger_retry` | Service (`std_srvs/Trigger`) | Memicu urutan Retry di sisi ROS 2: membatalkan Nav2/makro, menyinkronkan status objek dengan Teensy, dan mereset pose ke Start/Retry Zone. |

---

**Batas kemampuan standalone**: `/tr/field/set_side` dan `/tr/mission/trigger_retry` belum menentukan kanal host→Teensy untuk sisi/reset pose; **KEPUTUSAN DIPERLUKAN** pada `tr_interfaces` sebelum implementasi T3.2/T4.2/T5.1. Tidak boleh mengasumsikan ROS service otomatis mengubah state lokal Teensy. `PIN_ESTOP_SENSE` tetap pemilik status fisik; endpoint ROS bukan pemutus daya.

## 4. Kontrak Kepemilikan Pohon TF & Fusi Sensor EKF

### 4.1 Aturan Kepemilikan Transformasi (TF Tree)
Konflik TF (dua node menerbitkan transformasi yang sama) akan merusak navigasi Nav2 dan visualisasi RViz2. Kepemilikan dikunci sebagai berikut:

| Transformasi (`parent` $\rightarrow$ `child`) | Pemilik Tunggal (Publisher) | Catatan |
| :--- | :--- | :--- |
| `map` $\rightarrow$ `odom` | Static TF (saat hanya EKF lokal) **atau** Node Relokalisasi (jika ToF/LiDAR aktif) | Direset pada Start/Retry Zone atau saat relokalisasi dinding L1. |
| `odom` $\rightarrow$ `base_footprint` | **`ekf_filter_node` (`robot_localization`)** | **Teensy `swerve_base` dilarang keras menerbitkan TF ini.** |
| `base_footprint` $\rightarrow$ `base_link` | `robot_state_publisher` (URDF) | Pergeseran vertikal pusat sasis di atas lantai. |
| `base_link` $\rightarrow$ `imu_link`, `gripper_link`, `tof_*` | `robot_state_publisher` (URDF) | Posisi tetap sensor dan ujung gripper untuk perhitungan *footprint* pagar virtual. |

### 4.2 Matriks Penggunaan Sensor pada EKF (`robot_localization`)
Mode EKF dikunci pada **`two_d_mode: true`** dengan frekuensi $50\text{ Hz}$:
* **Input `/wheel/odom`**: Mengisi kecepatan linear (`vx`, `vy`) dan posisi relatif (`x`, `y`) jika telah terkalibrasi baik, serta `vyaw` sebagai pembanding.
* **Input `/imu/data`**: Mengisi orientasi absolut lokal (`yaw`) dan kecepatan sudut (`vyaw`) dengan kovarians kecil karena IMU jauh lebih tahan *slip* roda dibanding odometri swerve.
* **Aturan Penyetelan Kovarians**: Nilai kovarians odometri roda wajib diperbesar secara dinamis (atau disetel konservatif) ketika *pitch* IMU mendeteksi robot berada di tanjakan Ramp ($9.7^\circ$) karena potensi selip roda lebih tinggi.

---

## 5. Kontrak Prioritas Perintah Kecepatan

Untuk menjamin keselamatan robot semi-otomatis, perintah gerak memiliki hierarki prioritas ketat dari tertinggi ke terendah:

1. **Prioritas 0 — E-Stop Fisik (`ESTOP`)**: Daya aktuator terputus di hardware; Teensy dan ROS 2 mengunci target kecepatan ke nol.
2. **Prioritas 1 — Joystick USB Host Teensy (`MANUAL_OVERRIDE`)**: Selalu menang di level firmware Teensy. Begitu stick bergerak di luar *deadzone*, Teensy langsung memutus eksekusi `/cmd_vel` dari ROS 2 dan menerbitkan `/tr/joy_override = true`.
3. **Prioritas 2 — Pagar Virtual & Pembatas Keamanan (`SAFETY_CLAMP`)**: Memotong komponen vektor kecepatan yang mendorong proyeksi robot melewati batas terlarang (misal $x > 2500\text{ mm}$ di Transfer Area sisi Merah) dan membatasi kecepatan saat mode Ramp atau membawa blok.
4. **Prioritas 3 — Perintah ROS 2 (`twist_mux` $\rightarrow$ `/cmd_vel`)**: Hanya diteruskan Teensy ke kinematika ketika `/tr/joy_override = false`, tidak ada E-Stop, dan paket `/cmd_vel` belum melewati batas *timeout* ($200\text{ ms}$).