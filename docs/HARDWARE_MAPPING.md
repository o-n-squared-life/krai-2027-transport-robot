# Hardware, Geometri & Pinout Mapping — Swerve TR

**Status**: spesifikasi target repo implementasi baru; bukan bukti fitur sudah tersedia atau teruji. [Router/GSD](../AGENTS.md) menentukan workflow; [pemilik kontrak](DEV_SETUP.md#document-ownership) menentukan detail yang dibaca sesuai tugas. Semua placeholder fisik tetap **BELUM TERVERIFIKASI** sampai ada hasil ukur.

Dokumen ini adalah satu sumber kebenaran (*single source of truth*) yang menghubungkan nama logis di dalam kode dengan kondisi fisik perangkat keras **Transporter Robot (TR)** swerve 3 roda.

Seluruh item bertanda **`[PERLU VERIFIKASI FISIK]`** wajib diperiksa ulang dengan multimeter atau uji *bench* (roda terangkat) sebelum pengujian gerak di lantai.

---

Target terkunci adalah **Teensy 4.1 + 3× STM32F103C8**. Tabel pin menggambarkan alokasi target dan catatan prototipe, bukan hasil cek wiring repo baru. `PIN_ESTOP_SENSE`, pin katup master, dimensi footprint, rasio encoder, dan geometri yang belum diisi tetap wajib verifikasi; jangan mengambil nilai contoh sebagai hasil ukur. Retensi katup/E-Stop mengikuti [keputusan keselamatan terbuka](STATE_MACHINE_AND_FMEA.md#safety-decisions).

Dokumen ini **deskriptif saja**. Sumber pin kanonik adalah `config/robot.yaml`
plus `config/schema/robot.schema.json`; register keputusan terbuka untuk setiap
pin `TBD` ada di `config/README.md` § Open Pin Decisions dan diperiksa
`tools/scripts/check_pin_register.py`. Dokumen ini tidak pernah menimpa sumber
tersebut.

## 1. Konvensi Arah, Koordinat & Tanda (REP-103)

Semua perhitungan di `master/`, `slave/`, dan ROS 2 wajib memakai konvensi tunggal berikut:

* **Sumbu Robot (`base_link`)**:
  * $+x$ : Ke arah **depan** robot (sisi orientasi utama / sisi referensi gripper).
  * $+y$ : Ke arah **kiri** robot.
  * $+z$ : Ke arah **atas** (tegak lurus lantai).
  * $+\omega_z$ : Rotasi **berlawanan arah jarum jam (CCW)** dilihat dari atas.
* **Konvensi Modul Swerve**:
  * **Sudut Steering $0^\circ$**: Roda menghadap lurus searah $+x$ (maju).
  * **Arah Sudut Positif ($+\alpha$)**: Poros steering berputar **CCW** dilihat dari atas.
  * **Kecepatan Drive Positif ($+v$)**: Ketika sudut steering berada pada $0^\circ$, roda mendorong robot bergerak ke arah $+x$ (maju).
* **Aturan Koreksi Arah**: Apabila ada motor atau encoder yang terpasang terbalik secara fisik, koreksi dilakukan **hanya melalui konstanta tanda (`+1` atau `-1`) di file konfigurasi per modul**—jangan pernah membalik tanda di dalam rumus kinematika atau odometri.

---

## 2. Pemetaan Geometri & Alamat 3 Modul Swerve

```text
                        +X (Depan Robot)
                              ^
                              |
                       [ Modul 1 ]           <-- Posisi & nomor modul wajib
                        (rx1, ry1)               ditempel stiker fisik di sasis
                             / \
                            /   \
          +Y (Kiri) <------+ (0,0)
                          /       \
                         /         \
                 [ Modul 2 ]     [ Modul 3 ]
                  (rx2, ry2)      (rx3, ry3)
```

*(Catatan: Susunan segitiga di atas adalah ilustrasi topologi umum 3 roda. Pastikan posisi aktual tiap modul diukur dari titik pusat rotasi robot `base_link` hingga titik kontak ban menyentuh lantai).*

| ID Modul | Port UART Teensy | Posisi Fisik $(r_x, r_y)$ (m) | Offset Nol AS5600 (`STEER_ZERO_DEG`) | Tanda Steering / Drive | Status Verifikasi |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Modul 1** | `Serial5` | `[ISI HASIL UKUR: rx1, ry1]` | `[KALIBRASI PER MODUL]` | `[+1 / -1]` | `[PERLU VERIFIKASI FISIK]` |
| **Modul 2** | `Serial4` | `[ISI HASIL UKUR: rx2, ry2]` | `[KALIBRASI PER MODUL]` | `[+1 / -1]` | `[PERLU VERIFIKASI FISIK — cek tidak tertukar dgn Mod 3]` |
| **Modul 3** | `Serial3` | `[ISI HASIL UKUR: rx3, ry3]` | `[KALIBRASI PER MODUL]` | `[+1 / -1]` | `[PERLU VERIFIKASI FISIK — cek tidak tertukar dgn Mod 2]` |

### Parameter Mekanik Kunci untuk Odometri & Kinematika
* **Diameter Roda Efektif ($D_{\text{wheel}}$)**: `[UKUR DENGAN UJI DORONG LURUS 3 METER]` (catatan prototipe lama mengindikasikan keliling $\approx 0.309\text{ m}$ / diameter $\approx 98.4\text{ mm}$; wajib dikalibrasi ulang saat beban penuh).
* **Resolusi Encoder Steering Kuadratur**: $320\text{ ticks/rev}$ (pada sisi poros atau motor sesuai rasio gir modul saat ini).
* **Resolusi AS5600**: $12\text{-bit}$ ($4096\text{ langkah/putaran}$, $\approx 0.0879^\circ/\text{langkah}$) pada poros output steering.
* **Resolusi Encoder Drive (`DRIVE_TICKS_PER_REV`)**: `[ISI SESUAI SPESIFIKASI ENCODER DRIVE YANG SEDANG DIPASANG + RASIO GIR]`.

---

## 3. Pemetaan Pin STM32 (`slave/config/config.h`) & Resolusi Konflik

Ketiga modul memakai satu basis kode firmware `slave/`, namun konstanta kalibrasi (offset nol, arah encoder, dan gain PID) dipisahkan per ID modul.

### 3.1 Tabel Alokasi Pin STM32

| Subsistem | Fungsi Pin | Alokasi Pin STM32 | Mode / Periferal | Status & Catatan Penting |
| :--- | :--- | :--- | :--- | :--- |
| **Komunikasi Master** | UART1 TX / RX | `PB6` (TX) / `PB7` (RX) | `Serial1` (Remapped) | Terkunci. Karena `PB6`/`PB7` dipakai UART, **I2C1 default tidak boleh dipakai**. |
| **Motor Steering** | PWM / DIR | Sesuai `slave/config/config.h` | Timer PWM + GPIO | Tidak berubah dari prototipe kerja. |
| **Motor Drive** | PWM / DIR | Sesuai `slave/config/config.h` | Timer PWM + GPIO | Tidak berubah dari prototipe kerja. |
| **Encoder Steering (Kuadratur)** | Channel A / B | Sesuai `slave/config/config.h` | Hardware Timer Encoder / EXTINT | Direkomendasikan memakai **Hardware Timer Encoder Mode** STM32 agar akurat di $500\text{ Hz}$. |
| **Homing Lama** | Reed Switch | `PA8` | Digital Input (Pull-up) | Hanya aktif bila `HAS_AS5600 = 0` (akan pensiun setelah AS5600 aktif). |
| **Sensor Sudut Absolut (AS5600)** | I2C2 SCL / SDA | `PB10` (SCL) / `PB11` (SDA) | Hardware `I2C2` ($400\text{ kHz}$) | `[PERLU VERIFIKASI FISIK]` — Lihat audit konflik di Bagian 3.2. |
| **Encoder Drive** | Channel A / B | `PA9` / `PA10` | Interrupt / Timer | `[PERLU VERIFIKASI FISIK]` — Sedang dalam proses pemasangan; pastikan tidak bentrok dengan USB/USART1 default. |

### 3.2 Audit & Resolusi Konflik Pin STM32 (Wajib Diperhatikan Coding Agent)
1. **Konflik `PB6`/`PB7` (UART1 vs I2C1)**:
   * `Serial1` ke Teensy menggunakan pin remap `PB6` dan `PB7`. Pin yang sama merupakan pin default `I2C1` pada keluarga STM32F1/F4.
   * **Resolusi**: Sensor magnetik **AS5600 wajib dihubungkan ke `I2C2` (`PB10`/`PB11`)** (dengan resistor *pull-up* eksternal $2.2\text{ k}\Omega\text{--}4.7\text{ k}\Omega$ ke $3.3\text{ V}$).
2. **Pembebasan Pin Solenoid di `slave/config/config.h`**:
   * Pada prototipe awal sempat terdapat definisi pin solenoid (`solenoidGrip`) pada `slave/` yang berpotensi bentrok dengan `I2C2`.
   * **Resolusi**: Karena kendali gripper solenoid/pneumatik sudah dikunci **berada di Teensy `master/`**, seluruh definisi pin solenoid pada `slave/` wajib dibersihkan sehingga `PB10`/`PB11` sepenuhnya bebas untuk AS5600.
3. **Alokasi Pin Encoder Drive (`PA9`/`PA10`)**:
   * Karena USART1 sudah dipindah ke `PB6`/`PB7`, maka `PA9`/`PA10` bebas dari konflik UART. Namun pada sebagian board STM32, pin ini berdekatan dengan jalur USB atau Timer1 (`TIM1_CH2`/`CH3`). Pastikan kabel encoder drive terhubung sesuai definisi `config.h` dan gunakan *pull-up* internal/eksternal sesuai tipe output encoder (*open-collector* vs *push-pull*).

### 3.3 Mode Konfigurasi Kompilasi Sensor Steering di `slave/`
Firmware `slave/` wajib mendukung pemilihan mode sensor steering secara eksplisit melalui flag konfigurasi:

| Mode Sensor | Flag Konfigurasi | Perilaku Homing & Loop PID $500\text{ Hz}$ |
| :--- | :--- | :--- |
| **Mode Legacy** | `STEER_MODE_QUAD_REED` | Homing putar mencari reed switch `PA8`, lalu PID menggunakan encoder kuadratur. |
| **Mode AS5600 Murni** | `STEER_MODE_AS5600_ONLY` | Tanpa homing putar; sudut dibaca langsung dari AS5600 (`I2C2` $400\text{ kHz}$ + *I2C timeout/recovery*). |
| **Mode Hybrid (Rekomendasi Optimal)** | `STEER_MODE_HYBRID` | Saat boot, AS5600 menetapkan sudut nol absolut (*instant zeroing*) tanpa memutar roda; loop PID $500\text{ Hz}$ membaca encoder kuadratur (cepat & kebal EMI); AS5600 dipakai untuk pengecekan *drift* berkala saat diam. |

---

## 4. Pemetaan Periferal & Pin Teensy 4.1 (`master/`)

### 4.1 Periferal Komunikasi & Sensor Inti

| Subsistem | Periferal Teensy 4.1 | Fungsi | Status |
| :--- | :--- | :--- | :--- |
| **Host ROS 2 (Laptop/SBC)** | USB Device (`Serial`) | Transport eksklusif `micro-ROS` (`swerve_base`). **Dilarang ada `Serial.print` debug.** | Terkunci |
| **Joystick Operator** | USB Host (`USBHost_t36`) | Receiver dongle joystick. Jalur kendali prioritas tertinggi. *(Pastikan dongle memenuhi Rule 11.9: Bluetooth/Wi-Fi/Zigbee).* | Terkunci |
| **Slave Modul 1** | `Serial5` | UART dua arah ke STM32 Modul 1. | Terkunci |
| **Slave Modul 2** | `Serial4` | UART dua arah ke STM32 Modul 2. | `[VERIFIKASI URUTAN]` |
| **Slave Modul 3** | `Serial3` | UART dua arah ke STM32 Modul 3. | `[VERIFIKASI URUTAN]` |
| **Serial Debug** | `Serial8` | Log teks darurat lewat USB-TTL eksternal jika diperlukan. | Terkunci |
| **IMU (`BNO055`)** | `Wire1` (I2C1 Teensy) | Pembacaan orientasi *yaw* (*field-centric*, *heading hold*, EKF) dan *pitch* (deteksi Ramp). | Terkunci |
| **Data Logger** | SDIO Slot SD Card | Perekaman log telemetri lokal (pose, state makro, waktu siklus) saat bertanding tanpa laptop. | Terkunci |

### 4.2 Alokasi Kanal Gripper Solenoid/Pneumatik & Keselamatan di Teensy 4.1
Seluruh aktuator pneumatik dikendalikan Teensy melalui papan *driver* terisolasi (optocoupler + MOSFET/relay) agar gangguan induktif katup solenoid tidak me-reset Teensy:

| Kategori | Nama Kanal Logis | Arah GPIO | Fungsi Logis | Alokasi Pin |
| :--- | :--- | :--- | :--- | :--- |
| **Aktuator Gripper** | `PIN_SOL_GRIP_CLOSE` | Digital Out | Mengaktifkan katup jepit blok (Earth/Sky). | `[ALOKASI PIN FINAL]` |
| **Aktuator Gripper** | `PIN_SOL_GRIP_OPEN` | Digital Out | Mengaktifkan katup buka jepit *(diisi jika pakai katup 5/2 double solenoid; kosongkan jika single solenoid)*. | `[ALOKASI PIN FINAL]` |
| **Aktuator Lift/Arm** | `PIN_SOL_LIFT_UP` | Digital Out | Mengangkat mekanisme ke posisi bawa aman (*carry safe*). | `[ALOKASI PIN FINAL]` |
| **Aktuator Lift/Arm** | `PIN_SOL_LIFT_DOWN` | Digital Out | Menurunkan mekanisme ke ketinggian ambil/lepas *(jika double solenoid)*. | `[ALOKASI PIN FINAL]` |
| **Aktuator Mustika** | `PIN_SOL_MUSTIKA_ACT` | Digital Out | Katup khusus pemegang/pelepasan Mustika *(atau berbagi kanal jika mekanisme menyatu)*. | `[ALOKASI PIN FINAL]` |
| **Sensor Gripper** | `PIN_SNS_BLOCK_DETECT` | Digital In (Pull-up) | Limit switch / sensor optik verifikasi blok sudah masuk gripper. | `[ALOKASI PIN FINAL]` |
| **Sensor Lift** | `PIN_SNS_LIFT_TOP` | Digital In (Pull-up) | Reed switch silinder / limit switch konfirmasi posisi angkat aman (*Zero-Floor-Touch interlock*). | `[ALOKASI PIN FINAL]` |
| **Keselamatan (Rule 12.2)** | `PIN_ESTOP_SENSE` | Digital In (Pull-up) | Membaca kontak bantu tombol E-Stop fisik (*active-low* / *normally-closed* disarankan agar kabel putus langsung terbaca sebagai E-Stop). | `[ALOKASI PIN FINAL]` |
| **Indikator Operator** | `PIN_LED_STATUS` & `PIN_BUZZER` | Digital Out / PWM | Menampilkan jumlah blok ($0\text{--}3$), status makro, dan bunyi peringatan *fault*/interlock. | `[ALOKASI PIN FINAL]` |

### 4.3 Slot Ekspansi Sensor Navigasi Opsional (Rencana)
Disiapkan secara modular agar bisa ditambahkan tanpa mengubah pemetaan pin inti:
* **Array Sensor ToF (VL53L0X/VL53L1X)**: Disiapkan pada bus `Wire` (I2C0 Teensy) dengan *I2C multiplexer* (TCA9548A) atau pin `XSHUT` terpisah untuk *wall-following* Koridor Barat, penjaga tepi Ramp, dan relokalisasi dinding L1.
* **2D LiDAR (Jika memakai SBC di masa depan)**: Terhubung langsung ke port USB SBC ROS 2 (bukan ke Teensy), sehingga tidak membebani *bandwidth* serial micro-ROS.

---

## 5. Checklist Verifikasi Sebelum Menyalakan Daya Penuh
1. Pastikan seluruh ground logika (`GND`) Teensy, 3 STM32, dan IMU terhubung bersih, sementara ground daya motor & solenoid terpisah titik pertemuan (*star ground*) untuk meminimalkan *noise* I2C.
2. Tempel label fisik `MOD 1 (S5)`, `MOD 2 (S4)`, `MOD 3 (S3)` pada rangka setiap modul swerve.
3. Uji pembacaan `PIN_ESTOP_SENSE` dengan kabel dicabut: sistem wajib menganggapnya sebagai kondisi `ESTOP` (*fail-safe*).
4. Catat seluruh nilai hasil pengukuran ($r_x, r_y$, `STEER_ZERO_DEG`, `DRIVE_TICKS_PER_REV`, dan $D_{\text{wheel}}$) kembali ke dokumen ini setiap kali ada perubahan mekanik.