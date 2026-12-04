# Daftar Problem Robot (TR Swerve 3 Roda)

Kondisi per **4 Desember 2026**, dibandingkan dengan `main` commit `290d0a2`.

Label bukti:

- **Diamati**: terlihat pada robot atau serial monitor.
- **Dari kode**: dipastikan dengan membaca source; belum tentu sudah muncul di robot.
- **Dugaan**: penyebab yang masuk akal, belum dibuktikan di hardware.

## 1. Gejala pada robot (diamati)

| ID | Firmware yang dipakai | Gejala | Status |
| :--- | :--- | :--- | :--- |
| R-01 | `swerve-robot` | Steering modul belakang-kiri berputar terus (looping) | Terbuka |
| R-02 | `swerve-robot` + patch AS5600 | Gear modul belakang-kiri sempat lepas; AS5600 terbaca `magnet=0`, `homing=0` | Terbuka, kondisi gear dan magnet perlu dicek ulang |
| R-03 | `swerve-robot` + patch AS5600 | Modul belakang-kiri tidak steering dan tidak drive; modul lain hanya steering | Terbuka |
| R-04 | `swerve-robot` | Pada percobaan lain, modul selain belakang-kiri justru hanya bisa drive | Terbuka, hasil antar percobaan tidak konsisten |
| R-05 | Repo ini (`main` + log diagnostik) | Robot tidak bergerak. M1 `homed=1 fault=WATCHDOG`, M2 dan M3 `OFFLINE`, `joy=0` | Terbuka |
| R-06 | `prhyg/module` | Robot bergerak, tetapi masih ada bug yang belum dirinci | Terbuka |

## 2. Mengapa robot tidak bergerak dengan firmware `main`

| ID | Masalah | Bukti |
| :--- | :--- | :--- |
| M-01 | Gerak hanya diizinkan bila **ketiga** modul online, homed, dan tanpa fault (`kRequireAllModulesOnline = true`) | Dari kode |
| M-02 | Tanpa jumper di PB12/PB13, setiap STM32 membaca ID 1, sehingga M2 dan M3 tidak menjawab perintah untuknya | Dari kode; apakah ini penyebab M2/M3 `OFFLINE` masih dugaan |
| M-03 | Urutan port Teensy `Serial5, Serial4, Serial3`. Firmware lama yang sesuai kabel robot memakai `Serial3` untuk belakang-kiri dan `Serial4` untuk belakang-kanan | Dari kode; wiring fisik perlu dicek |
| M-04 | Protokol dua arah: kabel TX STM32 ke RX Teensy wajib ada. Firmware lama hanya satu arah, jadi jalur ini mungkin belum terpasang | Dugaan |
| M-05 | Gamepad tidak terdeteksi (`joy=0`) saat log diambil; bitmask tombol START (`0x200`) belum diverifikasi | Diamati / dugaan |

`fault=WATCHDOG` sebelum re-arm adalah kondisi normal.

## 3. Mekanik, sensor, dan firmware lama

| ID | Masalah | Bukti |
| :--- | :--- | :--- |
| H-01 | Steering **tidak punya encoder** (hanya reed switch dan AS5600), tetapi `swerve-robot` dan `module` memakai PB14/PB15 sebagai encoder steering. Kandidat penyebab R-01. Patch AS5600 hanya mengubah homing, bukan feedback steering | Dari kode + keterangan wiring; hubungan dengan R-01 dugaan |
| H-02 | Reed switch bertipe NC; logika homing lama kemungkinan terbalik | Dugaan |
| H-03 | `magnet=0` menggagalkan homing, sehingga steering dan drive modul tersebut diblokir | Dari kode (patch AS5600) |
| H-04 | Level kecepatan awal `swerve-robot` membatasi PWM drive ke 85, bisa terlalu lemah untuk memutar roda | Dari kode; efek di robot dugaan |

## 4. Kekurangan lain di `main`

### Kalibrasi dan kendali

| ID | Masalah |
| :--- | :--- |
| K-01 | `as5600_zero_rad`, `steer_dir`, `drive_dir` semua modul masih nilai awal (TBD) |
| K-02 | `steer_dir` dipakai pada pembacaan sensor **dan** pada PWM motor, sehingga arah sensor dan arah motor tidak bisa dikoreksi terpisah |
| K-03 | Bila AS5600 gagal dibaca saat boot atau 5 kali berturut-turut, modul menjadi tidak homed sampai di-reset |
| K-04 | Drive masih open-loop; `kDriveTicksPerRev = 1000` belum diukur |
| K-05 | Radius modul 0,25 m belum diukur (`config.h` lama memakai 0,40 m) |

### Keselamatan

| ID | Masalah |
| :--- | :--- |
| S-01 | Input E-Stop `INPUT_PULLUP` aktif-LOW: kabel putus terbaca sebagai E-Stop **tidak aktif** |
| S-02 | Tidak ada timeout data gamepad; hanya status koneksi USB yang diperiksa |
| S-03 | Setelah E-Stop lalu re-arm, motor gripper tetap `stop()`; tahanan jepit tidak dipulihkan |
| S-04 | Sensor lift masih stub yang selalu melaporkan pose aman, sehingga batas kecepatan saat membawa beban tidak pernah aktif |
| S-05 | Tombol `0x04` dipakai untuk ambil Mustika dan juga "Right Action" pada chord handover; pin dan mapping gripper masih TBD |

### Konfigurasi dan dokumen

| ID | Masalah |
| :--- | :--- |
| C-01 | `config/` belum menjadi sumber nilai firmware; header hasil generator tidak di-include dan tidak memuat pin |
| C-02 | `platformio.ini` masih `board_microros_distro = humble`, padahal host yang ingin dipakai ROS 2 Jazzy; `docs/` juga masih menyebut Humble |

## 5. Branch percobaan `feat/module-style-link`

Commit `716924c`, **belum di-merge**. Komunikasi satu arah seperti repo `module` (tanpa ID modul), steering memakai AS5600 + reed switch tanpa encoder, keduanya bisa dimatikan, urutan port `Serial5, Serial3, Serial4`.

- Sudah: unit test native, test generator, dan cek sintaks dengan stub.
- Belum: `pio run` dan uji di hardware.
- Menyimpang dari kontrak: watchdog 500 ms (syarat 100–150 ms), tanpa feedback modul, tidak sejalan dengan ADR-004.
- Tanpa drive encoder dan tanpa odometri roda.

## 6. Urutan penanganan yang disarankan

- [ ] Pasang kembali gear modul belakang-kiri dan pastikan tidak selip.
- [ ] Atur magnet AS5600 tiap modul sampai `magnet=1`.
- [ ] `pio run` pada branch `feat/module-style-link`.
- [ ] Uji per modul dengan **roda terangkat dari lantai** dan pemutus daya motor dalam jangkauan.
- [ ] Verifikasi level reed, arah sudut AS5600, arah motor steering dan drive.
- [ ] Ukur titik nol AS5600 dan radius modul.
- [ ] Putuskan protokol yang dipakai di `main` (dua arah dengan ID, atau satu arah) sebelum uji lantai.
- [ ] Tangani S-01 sampai S-04 sebelum uji lantai.
