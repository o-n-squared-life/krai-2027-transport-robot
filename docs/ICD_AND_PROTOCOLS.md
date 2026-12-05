# Interface Control Document (ICD) & Protokol Komunikasi — Swerve TR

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
* **Baud Rate**: Saat ini $115200\text{ bps}$ (kompatibel dengan prototipe dan `tuning-bridge/`). Target peningkatan pada fase *feedback* aktif adalah $460800\text{ bps}$ atau lebih tinggi agar pengiriman dua arah di $100\text{ Hz}$ memiliki margin waktu yang longgar.
* **Header Bersama**: Definisi ukuran struktur paket dan konstanta header wajib diletakkan pada satu berkas definisi bersama (`protocol.h`) agar `master/` dan `slave/` tidak pernah berbeda versi.

### 2.2 State Machine Parser Hybrid di Slave
Jalur `Serial1` (`PB6`/`PB7`) pada setiap STM32 melayani **dua jenis protokol sekaligus** secara aman melalui *state machine* tiga keadaan:
1. **`WAIT_HEADER`**: Menunggu byte pertama.
   * Jika byte pertama bernilai `0xAA` $\rightarrow$ masuk ke state **`BINARY_PAYLOAD`** (paket perintah operasi normal dari Master).
   * Jika byte pertama berupa karakter ASCII cetak lainnya $\rightarrow$ masuk ke state **`ASCII_LINE`** (baris perintah mode tuning PID dari PC via `tuning-bridge/`).
2. **`BINARY_PAYLOAD`**: Membaca payload biner sesuai panjang tetap, memverifikasi checksum/CRC, lalu mengeksekusi perintah motor.
   * **Failsafe Prioritas Operasi**: Begitu paket biner `0xAA` valid diterima saat mode telemetri tuning aktif, firmware Slave **wajib langsung mematikan mode tuning** agar robot tidak tertinggal dalam mode tuning ketika dikendarai normal.
3. **`ASCII_LINE`**: Mengumpulkan karakter hingga batas baris baru (`LF`) atau panjang buffer maksimum, lalu menyerahkan baris ke parser tuning.

### 2.3 Paket Biner Perintah (`Master` $\rightarrow$ `Slave`: `DriveCmd`)

| Urutan Byte | Nama Field | Tipe Data | Satuan & Rentang (Saat Ini) | Satuan & Rentang (Target Closed-Loop) | Keterangan |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Byte 0 | `header` | `uint8` | Tetap `0xAA` | Tetap `0xAA` | Penanda awal paket biner. |
| Byte 1–4 | `angle` | `float32` | Derajat ($-180^\circ$ s.d. $+180^\circ$) | Derajat ($-180^\circ$ s.d. $+180^\circ$) | Target sudut steering (konvensi CCW positif). |
| Byte 5–8 | `speed` | `float32` | PWM mentah ($-150$ s.d. $+150$) | Kecepatan roda ($\text{rps}$ atau $\text{m/s}$) | Transisi ke satuan fisik baru aktif setelah tuning PID drive selesai. |
| Byte 9 | `flags` *(Target V2)* | `uint8` | *(Belum ada di V1)* | Bitmask perintah | Bit 0: `enable_drive`, Bit 1: `brake_mode`, Bit 2: `rezero_steer`, Bit 3: `estop_asserted`. |
| Byte Akhir | `checksum` / `crc8` | `uint8` | XOR seluruh byte payload | CRC-8 (polinomial standar) | Paket dengan validasi gagal wajib dibuang tanpa mengubah target terakhir. |

* **Frekuensi Pengiriman**: $100\text{ Hz}$ (setiap $10\text{ ms}$) dari Teensy ke masing-masing modul secara paralel.

### 2.4 Paket Biner Umpan Balik (`Slave` $\rightarrow$ `Master`: `FeedbackPkt` — Target Tahap 1)

| Urutan Byte | Nama Field | Tipe Data | Satuan | Keterangan |
| :--- | :--- | :--- | :--- | :--- |
| Byte 0 | `header` | `uint8` | Tetap `0xBB` | Penanda paket *feedback* dari Slave ke Master. |
| Byte 1–4 | `steer_angle_deg` | `float32` | Derajat ($-180^\circ$ s.d. $+180^\circ$) | Sudut aktual poros steering terukur (hasil AS5600 / hybrid). |
| Byte 5–8 | `drive_ticks` | `int32` | Tick kumulatif bertanda | **Wajib kumulatif** (bukan selisih per paket), sehingga jika ada satu paket hilang, total jarak odometri tidak ikut hilang. |
| Byte 9–12 | `drive_vel_rps` | `float32` | $\text{rps}$ | Kecepatan roda terfilter di Slave untuk pemantauan selip dan diagnostik. |
| Byte 13 | `status_flags` | `uint8` | Bitmask status | Bit 0: `homing_ok`, Bit 1: `as5600_ok`, Bit 2: `watchdog_tripped`, Bit 3: `tuning_active`, Bit 4: `fault_active`. |
| Byte 14 | `crc8` | `uint8` | CRC-8 | Validasi integritas seluruh byte sebelumnya. |

* **Frekuensi Pengiriman**: $50\text{--}100\text{ Hz}$.
* **Deteksi Data Basi (*Stale Detection*) di Master**: Jika Teensy tidak menerima paket `0xBB` valid dari suatu modul selama lebih dari $50\text{ ms}$, modul tersebut ditandai `STALE` dan dilaporkan ke *state machine* keamanan.

### 2.5 Protokol Teks ASCII Mode Tuning PID
Digunakan khusus bersama `tuning-bridge/` dan `tools/pid-tuner/swerve-pid-tuner.html`:
* **Perintah Jembatan (ditangani Teensy `tuning-bridge/`, tidak diteruskan ke STM32)**:
  * `MOD <1|2|3>` — Memilih jalur UART modul STM32 yang aktif direlay ke PC.
* **Perintah PC $\rightarrow$ Slave**:
  * `SET <S|D> <kp> <ki> <kd> <kf>` — Memperbarui parameter gain untuk loop Steering (`S`) atau Drive (`D`).
  * `TGT <S|D> <nilai>` — Mengirim *setpoint* langkah (derajat untuk `S`, $\text{rps}$ untuk `D`).
  * `TEL <S|D> <0|1>` — Mematikan atau mengaktifkan aliran telemetri sekaligus mengambil alih loop aktuator terkait.
  * `GET` — Meminta Slave melaporkan gain aktif saat ini.
  * `STOP` / `RUN` — Mematikan output PWM secara perangkat lunak (bukan pengganti E-Stop fisik) atau melanjutkan.
* **Respon Slave $\rightarrow$ PC**:
  * `T,<ms>,<S|D>,<target>,<terukur>,<pwm>` — Baris telemetri grafik real-time.
  * `CFG,<S|D>,<kp>,<ki>,<kd>,<kf>` — Konfirmasi gain aktif.

### 2.6 Kontrak Watchdog UART
* **Saat ini**: `DRIVE_CMD_TIMEOUT = 500 ms`.
* **Target Operasi Lomba**: $100\text{--}150\text{ ms}$. Jika tidak ada paket `0xAA` valid dalam rentang waktu tersebut, STM32 wajib langsung mengenolkan PWM motor drive dan steering serta menaikkan bit `watchdog_tripped`.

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

### 3.4 Kontrak Vision & Auto-Grip (Usulan, ADR-010)

Alur: `kamera -> vision_node -> node trigger -> /tr/gripper/cmd -> Teensy (cek syarat) -> FSM gripper`.

| Topik (dari `vision_swerve`) | Tipe | Isi |
| :--- | :--- | :--- |
| `vision/detections` | `vision_msgs/msg/Detection2DArray` | Objek, kelas `MERAH`/`BIRU`/`SKYBLOCK`, skor, `track_id` |
| `vision/target_point` | `geometry_msgs/msg/PointStamped` | Target prioritas di bidang lantai; hanya bila kalibrasi lengkap |
| `vision/target_distance` | `std_msgs/msg/Float32` | Jarak target (cm); hanya bila estimasi jarak aktif |
| `vision/status` | `std_msgs/msg/String` | JSON status, termasuk `camera_ok` |

**Syarat node trigger sebelum meminta pengambilan**: target stabil beberapa frame dengan `track_id` sama, di tengah dan dalam jangkauan, data segar, chassis diam, satu permintaan per target. Ambang angka: **TBD**.

**Syarat di Teensy**: perintah asal vision harus dapat dibedakan dari perintah operator; E-Stop tidak aktif; FSM dan interlock inventaris mengizinkan; izin operator terpenuhi (tombol: **TBD**). Hanya aksi ambil blok yang diterima dari vision. `/cmd_vel` mengikuti Bagian 5.

**Status implementasi**: firmware belum menerima `/cmd_vel` maupun `/tr/gripper/cmd`. FSM gripper menganggap pengambilan selesai berdasarkan waktu, tanpa sensor konfirmasi.

---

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