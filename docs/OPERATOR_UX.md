# Spesifikasi Antarmuka Operator (UX) & Kendali Joystick — Swerve TR

**Status**: spesifikasi target repo implementasi baru; bukan bukti fitur sudah tersedia atau teruji. [Router/GSD](../AGENTS.md) menentukan workflow; [pemilik kontrak](DEV_SETUP.md#document-ownership) menentukan detail yang dibaca sesuai tugas. Semua placeholder fisik tetap **BELUM TERVERIFIKASI** sampai ada hasil ukur.

Dokumen ini mendefinisikan desain antarmuka manusia–mesin (*Human-Machine Interface*) untuk operator **Transporter Robot (TR)** selama pertandingan berdurasi $180\text{ detik}$.

Karena **TR dan BR dilarang berkomunikasi selama pertandingan (Rule 11.11)**, kejelasan kendali joystick dan umpan balik visual/audio pada robot sangat krusial agar operator dapat menyinkronkan pengiriman blok serta serah-terima Mustika secara cepat dan bebas kesalahan.

---

## 1. Filosofi Kendali Semi-Otomatis

1. **Bebas Beban Orientasi (*Field-Centric Default*)**: Operator mendorong stick ke arah tujuan di lapangan (utara/selatan/timur/barat), bukan memikirkan ke mana bagian depan robot sedang menghadap.
2. **Instant Manual Override**: Setiap saat makro otomatis berjalan, cukup menggerakkan salah satu stick analog melewati *deadzone* untuk membatalkan makro secara seketika dan mengambil alih kendali penuh tanpa perlu menekan tombol batal terpisah.
3. **Anti Salah Pencet (*Error-Proofing*)**: Aksi berisiko tinggi (seperti pelepasan Mustika, pemicu Retry, atau *Re-Arm* pasca E-Stop) wajib menggunakan aksi **tahan tombol (*hold*)** atau **kombinasi dua tombol (*chord*)**, bukan ketukan tunggal.
4. **Indikator Tanpa Layar**: Karena laptop tidak boleh berada di lapangan saat match (Rule 11.8), seluruh status penting (jumlah blok, mode aktif, error) harus bisa dibaca operator dalam sekilas dari LED dan suara buzzer pada robot.

---

## 2. Pemetaan Input Joystick (`USBHost_t36` di Teensy `master/`)

Tata letak berikut dirancang untuk kontroler bergaya gamepad standar (dua stick analog, D-pad, 4 tombol aksi, 2 bumper `L1`/`R1`, 2 trigger `L2`/`R2`, dan tombol sistem). Pemetaan pin tombol spesifik di `master/` mengikuti urutan logis ini:

### 2.1 Kendali Gerak Swerve 3 Roda (Analog & D-Pad)

| Kontrol Input | Fungsi Utama | Perilaku & Catatan Pemrograman |
| :--- | :--- | :--- |
| **Stick Kiri ($X, Y$)** | Translasi ($v_x, v_y$) *Field-Centric* | Maju/mundur & *strafe* kiri/kanan relatif terhadap sudut *yaw* nol lapangan. |
| **Stick Kanan ($X$)** | Rotasi ($\omega_z$, CCW/CW) | Saat berada di dalam *deadzone*, sistem mengaktifkan ***Heading Hold*** (PID *yaw* menahan arah terakhir). |
| **D-Pad (Atas / Kiri / Bawah / Kanan)** | *Snap-to-Angle* | Mengunci target *heading* robot secara instan ke $0^\circ$, $90^\circ$, $180^\circ$, atau $270^\circ$ (sangat membantu untuk meluruskan badan sebelum masuk Ramp atau Transfer Area). |
| **Trigger Kiri (`L2`) — Tahan** | Mode Presisi (*Slow / Fine Align*) | Menurunkan skala kecepatan maksimum ke $30\%\text{--}40\%$ untuk penyelarasan presisi di Grid Sky Block, Ramp, dan Transfer Area. |
| **Trigger Kanan (`R2`) — Tahan** | Mode Cepat (*Boost / Transit*) | Mengizinkan kecepatan jelajah penuh di lintasan terbuka (otomatis dibatasi jika robot sedang berada pada sub-mode `RAMP_ASSIST` atau lift belum pada `CARRYING_LOCKED`). |

### 2.2 Pemrosesan Sinyal Analog
* **Deadzone**: $8\%\text{--}12\%$ di sekitar titik tengah stick agar drift potensiometer tidak memicu gerak sendiri atau membatalkan makro secara tidak sengaja.
* **Kurva Expo (Respon Non-Linear)**: Menerapkan kurva pangkat/kubik ringan pada input analog sehingga dorongan stick kecil terasa sangat halus untuk *docking*, namun dorongan penuh tetap mencapai kecepatan maksimum.
* **Slew Rate Limiter**: Membatasi laju perubahan perintah kecepatan sehingga perpindahan stick mendadak tidak membuat roda selip atau menjatuhkan tumpukan 3 blok.

### 2.3 Kendali Gripper Solenoid / Pneumatik

| Kontrol Input | Fungsi | Pengaman & Interlock |
| :--- | :--- | :--- |
| **Tombol Aksi Bawah (misal Cross / A)** | Ambil Blok (`GRAB_EARTH` / `GRAB_SKY`) | Menjalankan urutan FSM `PREPARE -> ENGAGE -> LIFT_SAFE`. Otomatis ditolak jika `block_count == 3` atau `has_mustika == true`. |
| **Tombol Aksi Kanan (misal Circle / B)** | Lepas Blok di Lantai (`RELEASE_FLOOR`) | Aktif hanya ketika `block_count > 0` dan `has_mustika == false`. Membuka jepit dan mereset `block_count = 0`. |
| **Tombol Aksi Atas (misal Triangle / Y)** | Ambil Mustika (`GRAB_MUSTIKA`) | Hanya aktif jika `block_count == 0`. Mengatur gripper ke ketinggian Mustika Pillar ($\approx 554\text{ mm}$ pusat bola) dan menjepit bola. |
| **Bumper Kanan (`R1`) + Tombol Aksi Kanan — TAHAN $300\text{ ms}$** | Serah-Terima Langsung Mustika (`HANDOVER_MUSTIKA`) | **Konfirmasi ganda wajib** (Rule 3.4.5): operator baru menahan kombinasi ini setelah melihat secara visual bahwa bola sudah ditopang penuh oleh BR di Transfer Area. |
| **Bumper Kiri (`L1`) + D-Pad Atas / Bawah** | Koreksi Manual Hitungan Blok (`+1` / `-1`) | Cadangan darurat apabila terjadi *brownout* Teensy atau salah baca sensor deteksi blok di tengah match. |

### 2.4 Pemicu Makro Semi-Otomatis & Fungsi Sistem

| Kontrol Input | Fungsi | Catatan Keamanan |
| :--- | :--- | :--- |
| **Bumper Kiri (`L1`) + Tombol Aksi Bawah** | Makro `E_TRIP` (Storage $\rightarrow$ Transfer Area) | Hanya aktif jika stick berada di dalam *deadzone*. |
| **Bumper Kiri (`L1`) + Tombol Aksi Kiri (Square / X)** | Makro `S_TRIP` (Grid Sky Block $\rightarrow$ Transfer Area) | Hanya aktif jika stick berada di dalam *deadzone*. |
| **Bumper Kiri (`L1`) + Tombol Aksi Atas** | Makro `MUSTIKA_TRIP` | Hanya dipicu operator setelah mengamati **Sanctuary Mandate** terpenuhi (minimal 2 Complete Tower bersamaan, minimal 1 di Shared Area). |
| **Tombol `Select` / `Share` — TAHAN $500\text{ ms}$** | Reset *Yaw* Nol (*Field-Centric Zero*) | Menjadikan arah hadap robot saat ini sebagai referensi $0^\circ$ lapangan jika IMU mengalami *drift*. |
| **Tombol `L1` + `R1` + `Select`** | Toggle Darurat *Field-Centric* $\leftrightarrow$ *Robot-Centric* | Jalur penyelamatan instan jika IMU `BNO055` mengalami error di tengah pertandingan. |
| **Tombol `Start` / `Options` — TAHAN $300\text{ ms}$** | Mode Retry (`RETRY_HOLD`) & *Resume* | Penekanan pertama masuk `RETRY_HOLD` (simpan blok, reset Mustika); penekanan ulang di Start/Retry Zone mereset pose dan melanjutkan permainan. |
| **Tombol `L1` + `R1` + `Start`** | *Re-Arm* Pasca E-Stop | Wajib ditekan setelah tombol E-Stop fisik ditarik kembali dan kedua stick berada di posisi netral. |

---

## 3. Umpan Balik Visual (LED) & Audio (Buzzer) pada Robot

Indikator dipasang di bagian atas rangka TR agar selalu terlihat jelas oleh operator dari pinggir lapangan sepanjang $11\text{ m}$:

### 3.1 Indikator Jumlah Blok & Status Objek (Bar LED / 3 LED Terpisah)

| Tampilan LED Objek | Arti Status |
| :--- | :--- |
| **Mati (0 LED)** | Kosong (`block_count = 0`, `has_mustika = false`). |
| **1 / 2 / 3 LED Putih atau Biru Menyala** | Menunjukkan jumlah blok yang sedang dibawa ($1$, $2$, atau penuh $3$ blok). |
| **3 LED Berkedip Kuning Terang** | Sedang membawa **Mustika** (`has_mustika = true`, tombol ambil blok terkunci). |
| **Berkedip Merah Cepat** | Peringatan posisi lift belum aman (`LIFT_SAFE` belum terverifikasi). |

### 3.2 Indikator Status Sistem Utama (LED Status Utama + Buzzer)

| State / Kejadian | Warna & Pola LED Status | Pola Bunyi Buzzer |
| :--- | :--- | :--- |
| **`BOOT` / `HOMING_INIT`** | Biru berkedip lambat | 1 *beep* pendek saat selesai homing. |
| **`IDLE_READY` / `MANUAL_DRIVE`** | Hijau menyala stabil | Diam. |
| **`MANUAL_DRIVE` (Mode *Robot-Centric* Darurat)** | Hijau berkedip lambat | 2 *beep* pendek saat berpindah mode. |
| **`MACRO_AUTO` Aktif** | Sian (*Cyan*) menyala stabil | 1 *beep* nada naik saat mulai; 1 *beep* panjang halus saat selesai. |
| **`RAMP_ASSIST` Aktif** | Ungu menyala stabil | 1 *beep* singkat saat masuk zona Ramp. |
| **Pagar Virtual Menyentuh Batas ($x = 2500\text{ mm}$)** | Oranye berkedip cepat | *Beep* pendek berulang cepat selama stick mendorong ke arah terlarang. |
| **Interlock Ditolak** (misal coba ambil blok ke-4) | Merah berkedip 2 kali | 2 *beep* nada rendah (*error reject*). |
| **`RETRY_HOLD`** | Kuning berkedip lambat | 1 *beep* sedang saat masuk Retry. |
| **`FAILSAFE_STOP` / `ESTOP_LATCHED`** | Merah berkedip cepat terus-menerus | Pola alarm putus-putus hingga di-*Re-Arm* atau pulih. |

---

## 4. Alur Koordinasi Operator Selama Pertandingan (Tanpa Komunikasi TR–BR)

1. **Sinkronisasi Visual di Transfer Area**: Karena TR dan BR tidak boleh saling berkirim sinyal (Rule 11.11), tim menyepakati posisi fisik penempatan blok di lantai Transfer Area ($1000 \times 1000\text{ mm}$) sebelum pertandingan. Operator TR mundur keluar segera setelah blok dilepas agar BR dapat langsung mengambil blok tanpa tabrakan.
2. **Prosedur Serah-Terima Langsung Mustika**:
   * Operator menunggu secara visual sampai BR menyelesaikan **Sanctuary Mandate** (2 menara utuh bersamaan, minimal 1 di Shared Area).
   * Operator mengarahkan TR mengambil Mustika dan menaikkan robot ke Transfer Area, lalu berhenti pada pose serah-terima yang telah disepakati.
   * Operator menunggu hingga mekanisme penampung BR benar-benar menopang bola Mustika, barulah operator **menahan tombol konfirmasi ganda (`R1` + Aksi Kanan)** untuk membuka katup gripper.
3. **Prosedur Cepat Saat Retry**:
   * Begitu wasit menyetujui panggilan *"Retry!"*, operator menekan `Start` (tahan $300\text{ ms}$) untuk masuk `RETRY_HOLD` sebelum anggota tim mengangkat TR (memastikan roda berhenti dan blok tidak terlepas).
   * Setelah TR diletakkan di Start/Retry Zone dan wasit memberi izin jalan, operator menekan *Resume* untuk mereset pose odometri ke koordinat Start/Retry Zone dan langsung melanjutkan perjalanan.

---

**Interpretasi safety**: input Retry/Resume tidak boleh dianggap izin melepas Mustika fisik atau otomatis re-arm. Putus host saat manual berbeda dari pembatalan kontrol ROS; lihat [FSM/FMEA](STATE_MACHINE_AND_FMEA.md#safety-decisions). Pola indikator harus tetap lokal di Teensy, bukan bergantung laptop. Rilis Mustika selalu chord `R1` + Aksi Kanan selama `300 ms`, setelah BR menopang secara visual.

## 5. Catatan Kepatuhan Radio (Rule 11.9 & 11.10)

* **Protokol Nirkabel Sah**: Komunikasi kontroler manual TR hanya diizinkan memakai **Wi-Fi (IEEE 802.11)**, **Zigbee (IEEE 802.15.4)**, atau **Bluetooth**. Pastikan dongle yang terpasang pada port USB Host Teensy menggunakan salah satu standar tersebut (bukan dongle $2.4\text{ GHz}$ *proprietary*).
* **Ketahanan Interferensi**: Panitia tidak menjamin kualitas sinyal RF di gedung lomba. Oleh karena itu, *watchdog* putus sinyal joystick ($150\text{--}200\text{ ms}$) dan pemulihan koneksi otomatis pada `USBHost_t36` wajib diuji secara menyeluruh sebelum kompetisi.