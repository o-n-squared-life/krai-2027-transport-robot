# Desain State Machine & Failure Mode Analysis (FMEA) — Swerve TR

**Status**: spesifikasi target repo implementasi baru; bukan bukti fitur sudah tersedia atau teruji. [Router/GSD](../AGENTS.md) menentukan workflow; [pemilik kontrak](DEV_SETUP.md#document-ownership) menentukan detail yang dibaca sesuai tugas. Semua placeholder fisik tetap **BELUM TERVERIFIKASI** sampai ada hasil ukur.

Dokumen ini mengunci perilaku logika **Transporter Robot (TR)** pada kondisi operasi normal, transisi semi-otomatis, hingga penanganan kegagalan kritis (*edge cases*) sesuai aturan **ABU Robocon 2027 V1.1**.

Seluruh *state machine* pada dokumen ini wajib diimplementasikan secara **non-blocking** (tanpa fungsi `delay()`), memiliki **timeout eksplisit**, dan memiliki **jalur pemulihan aman**.

---

## 1. State Machine Tingkat Atas (Master System FSM di Teensy)

```text
                       [Power On]
                           |
                           v
                      +----------+
                      |   BOOT   |
                      +----+-----+
                           | (Periferal, IMU & 3 Slave siap)
                           v
                    +--------------+
                    |  HOMING_INIT |  (AS5600 zeroing / reed switch homing)
                    +------+-------+
                           | (Semua modul homing_ok = true)
                           v
                     +------------+
           +-------->| IDLE_READY |<--------+
           |         +-----+------+         |
           |               |                |
    (Stick netral    (Stick gerak)    (Tombol makro
     / makro selesai)      |           & ROS/Teensy siap)
           |               v                |
           |       +--------------+         v
           +-------+ MANUAL_DRIVE |   +------------+
                   |  (+ Assist)  |<--| MACRO_AUTO |
                   +-------+------+   +-----+------+
                           |    ^           |
         (Instant Override |    +-----------+ (Stick keluar deadzone)
          atau masuk Ramp) |
                           v
                 (Sub-mode RAMP_ASSIST aktif otomatis
                  saat di area ramp / pitch IMU > ambang)

  === JALUR INTERUPSI GLOBAL (Berlaku dari SEMUA State) ===
  * E-Stop fisik aktif        ---> [ ESTOP_LATCHED ]  (Harus re-arm aman saat dilepas)
  * Tombol / Sinyal Retry      ---> [ RETRY_HOLD ]     (Batal makro, simpan blok, hapus Mustika)
  * Watchdog / Slave kritis    ---> [ FAILSAFE_STOP ]  (Hentikan drive, kunci posisi gripper)
```

### 1.1 Tabel Spesifikasi State Tingkat Atas

| State | Syarat Masuk | Perilaku Aktuator & Kontrol | Syarat Keluar |
| :--- | :--- | :--- | :--- |
| **`BOOT`** | Power-on / Reset Teensy. | Seluruh output drive nol; katup solenoid berada pada kondisi awal aman; inisialisasi IMU (`BNO055`), USB Host, UART 3 Slave, dan SD card. | Inisialisasi periferal selesai & status 3 Slave diterima (timeout $3\text{ s}$ $\rightarrow$ `FAILSAFE_STOP` dengan kode diagnostik). |
| **`HOMING_INIT`** | Keluar dari `BOOT` tanpa E-Stop. | Menjalankan penetapan nol sudut steering (pembacaan instan AS5600 pada mode AS5600/Hybrid, atau rutinitas homing reed switch pada mode Legacy). Gripper ke posisi lipat awal ($700 \times 700 \times 700\text{ mm}$). | Ketiga modul melaporkan `homing_ok = true` (timeout $5\text{ s}$). |
| **`IDLE_READY`** | Homing selesai, makro selesai, atau baru *re-arm* dari Retry/E-Stop. | Kecepatan drive nol; steering menahan sudut terakhir (*angle hold*); siap menerima input stick manual atau pemicu makro. | Stick keluar *deadzone* $\rightarrow$ `MANUAL_DRIVE`; tombol makro ditekan $\rightarrow$ `MACRO_AUTO`. |
| **`MANUAL_DRIVE`** | Operator menggerakkan joystick USB Host. | Teensy menerbitkan `/tr/joy_override = true`. Menjalankan *field-centric*, *heading hold*, *snap-to-angle*, *slew rate*, dan pagar virtual. Tombol gripper dikendalikan operator melalui FSM gripper. | Operator melepas stick & menekan tombol makro $\rightarrow$ `MACRO_AUTO`; atau masuk kondisi darurat/Retry. |
| **`MACRO_AUTO`** | Operator memicu tombol makro (E-Trip, S-Trip, Mustika Trip) saat stick netral. | Teensy menerbitkan `/tr/joy_override = false` dan mengeksekusi `/cmd_vel` dari Nav2 (atau makro ringan Teensy) serta urutan FSM gripper. | Makro selesai $\rightarrow$ `IDLE_READY`; **stick keluar *deadzone* $\rightarrow$ instan kembali ke `MANUAL_DRIVE`**; timeout/error $\rightarrow$ `IDLE_READY` + alarm buzzer. |
| **`RETRY_HOLD`** | Operator menekan kombinasi tombol Retry (atau panggilan service Retry ROS 2). | Membatalkan Nav2 & makro aktif, mengenolkan perintah kecepatan roda, **mempertahankan katup jepit & hitungan blok** (Rule 5.3.2), namun **mereset status Mustika** ke kosong. Menunggu robot diletakkan di Start/Retry Zone. | Operator menekan tombol *Reset Pose & Resume* setelah wasit mengizinkan restart $\rightarrow$ `IDLE_READY`. |
| **`FAILSAFE_STOP`** | Lebih dari $0$ modul Slave *stale*/timeout, atau sinyal joystick putus saat `MANUAL_DRIVE`. | Segera mengenolkan kecepatan drive dan menahan orientasi steering (pada tanjakan Ramp, aktifkan mode pengereman motor agar tidak meluncur mundur). Gripper menahan posisi jepit. | Kondisi gangguan pulih **dan** stick berada di posisi netral $\rightarrow$ `IDLE_READY`. |
| **`ESTOP_LATCHED`** | `PIN_ESTOP_SENSE` terbaca aktif (daya aktuator terputus fisik). | Seluruh target PWM/kecepatan dan perintah makro di-reset ke nol; `/tr/estop_state = true`. Memblokir gerak otomatis meskipun tombol E-Stop ditarik kembali. | `PIN_ESTOP_SENSE` tidak aktif, stick joystick netral, **dan** operator menekan tombol konfirmasi *Re-Arm* $\rightarrow$ `HOMING_INIT` atau `IDLE_READY`. |

### 1.2 Sub-Mode Khusus Lapangan (`RAMP_ASSIST` & Pagar Virtual)
* **`RAMP_ASSIST`**: Aktif saat pose berada pada zona Ramp ($x: 1500\text{--}2500\text{ mm},\; y: 4700\text{--}8200\text{ mm}$ sisi Merah) atau ketika *pitch* IMU melampaui ambang tanjakan ($\approx 5^\circ$). Efek software: mengunci *heading hold* sejajar sumbu Ramp, menurunkan batas kecepatan & akselerasi maksimum, mengaktifkan batas koreksi lateral (dan penjaga tepi ToF bila terpasang), serta menerapkan faktor proyeksi $\cos(9.7^\circ) \approx 0.986$ pada odometri.
* **Pagar Virtual Transfer Area**: Ketika robot berada di Transfer Area, komponen kecepatan ke arah Level 1 ($+x$ pada sisi Merah, $-x$ pada sisi Biru) dipotong menjadi nol apabila proyeksi ujung terluar *footprint* (termasuk ekstensi gripper) menyentuh batas $x = 2500\text{ mm}$ (sisi Merah) atau $x = 8500\text{ mm}$ (sisi Biru).

---

## 2. State Machine Gripper Solenoid / Pneumatik (Teensy `master/`)

Seluruh transisi katup pneumatik menggunakan pengatur waktu non-blocking (`t_actuate`) dan konfirmasi sensor bila terpasang:

```text
  [ IDLE_EMPTY ]  (block_count = 0, has_mustika = false)
        |
        | (Perintah GRAB_EARTH / GRAB_SKY / GRAB_MUSTIKA — lolos cek interlock)
        v
  [ PREPARE ]     (Buka jepit, posisikan ketinggian ambil; timer t_prep)
        |
        v
  [ ENGAGE ]      (Aktifkan solenoid jepit; tunggu sensor deteksi / timer t_grip)
        |
        v
  [ LIFT_SAFE ]   (Aktifkan solenoid angkat; WAJIB verifikasi tinggi aman / timer t_lift)
        |         (Kecepatan robot dibatasi rendah selama state ini!)
        v
  [ CARRYING_LOCKED ]  (Katup angkat terkunci atas; block_count++ atau has_mustika=true)
        |
        +---(Jika block_count < 3 & perintah ambil lagi)---> [ PREPARE ] (slot berikutnya)
        |
        +---(Jika bawa blok & perintah RELEASE di Transfer Area)---> [ RELEASE_FLOOR ]
        |                                                                  |
        +---(Jika bawa Mustika & di Transfer Area)---> [ HANDOVER_ARMED ]  |
                                                              |            |
                                            (Operator TAHAN tombol rilis)  |
                                                              v            v
                                                    [ RELEASE_MUSTIKA ] -> [ IDLE_EMPTY ]
```

### 2.1 Tabel Interlock Aturan Lomba pada FSM Gripper

| Aturan Robocon 2027 | Logika Interlock Wajib di Firmware Teensy | Respons Jika Dilanggar |
| :--- | :--- | :--- |
| **Batas Bawa 3 Blok** (Rule 3.4.3, 6.4) | Perintah `GRAB_EARTH` / `GRAB_SKY` ditolak jika `block_count >= 3`. | Abaikan perintah, bunyikan buzzer pola *reject*, kirim kode `ERR_CARRY_LIMIT`. |
| **Larangan Campur Mustika & Blok** (Rule 3.4.6, 6.4) | Perintah `GRAB_MUSTIKA` ditolak jika `block_count > 0`; perintah ambil blok ditolak jika `has_mustika == true`. | Abaikan perintah, bunyikan buzzer *reject*, kirim kode `ERR_MUSTIKA_MUTEX`. |
| **Zero-Floor-Touch** (Rule 5.1.4, 6.3) | Selama `block_count > 0`, dilarang menurunkan lift di luar Storage Area, Ground Shared Area, atau Transfer Area. Kecepatan robot dibatasi sampai state mencapai `CARRYING_LOCKED`. | Kunci katup angkat di posisi atas; batasi kecepatan linear & akselerasi. |
| **Direct Handover Mustika** (Rule 3.4.5, 6.2) | Saat `has_mustika == true`, perintah rilis otomatis dinonaktifkan. Pelepasan hanya dieksekusi jika operator **menahan tombol rilis** selama durasi konfirmasi (misal $300\text{ ms}$) setelah memastikan BR menopang bola. | Tetap menahan bola sampai konfirmasi operator penuh. |
| **Retensi Blok saat Retry** (Rule 5.3.2) | Saat `RETRY_HOLD`, pertahankan status katup jepit dan nilai `block_count`, tetapi reset `has_mustika = false`. | Mencegah blok terjatuh saat robot diangkat kembali ke Start/Retry Zone. |

### 2.2 Perilaku *Safe State* Berdasarkan Tipe Katup Solenoid
Pilihan tipe katup pneumatik secara langsung menentukan logika output Teensy saat *Watchdog*, *Retry*, dan *E-Stop*:

| Tipe Katup Solenoid | Perilaku Saat Daya Putus (E-Stop Fisik) | Konsekuensi & Strategi Software |
| :--- | :--- | :--- |
| **5/2 *Double Solenoid* (Direkomendasikan untuk Jepit & Lift)** | Katup **tetap pada posisi terakhir** (memori mekanis) selama tekanan udara di tangki masih ada. | Blok **tidak jatuh** saat E-Stop atau Retry. Di software, sinyal pulsa aktuasi (misal $100\text{--}200\text{ ms}$) sudah cukup memindahkan katup; setelah *re-arm*, firmware tidak boleh otomatis mengubah posisi katup sebelum diperintah operator. |
| **5/2 atau 3/2 *Single Solenoid Spring-Return*** | Katup langsung **kembali ke posisi pegas (default)** saat listrik padam. | Pastikan konfigurasi selang pneumatik menempatkan posisi **pegas/default pada kondisi MENJEPIT dan TERANGKAT** (*fail-closed / fail-up*) agar blok tidak jatuh ke lantai ketika E-Stop ditekan. |

---

<a id="safety-decisions"></a>
## Keputusan keselamatan terbuka dan batas interpretasi

- **Host terputus**: saat `MANUAL_DRIVE`, putus micro-ROS tidak boleh membatalkan/menghambat joystick lokal. Saat ROS mengendalikan gerak, batalkan makro ROS dan kedaluwarsakan perintahnya secara aman; jangan mempertahankan velocity stale. FMEA USB→IDLE_READY berlaku pada kontrol ROS, bukan perintah menghentikan manual yang sehat.
- **Master vs slave watchdog**: master meminta stop/hold/brake pada modul yang masih dapat dihubungi; slave yang kehilangan komunikasi mengikuti kontrak PWM nol [ICD](ICD_AND_PROTOCOLS.md). **KEPUTUSAN DIPERLUKAN**: brake/hold yang benar-benar tersedia saat UART/daya hilang, terutama ramp. Jangan menjanjikan active hold pada modul tanpa daya atau output yang sudah dinolkan.
- **Mustika**: “tahan tombol rilis” pada diagram/tabel berarti **R1 + Aksi Kanan selama 300 ms**, hanya setelah operator memastikan BR menopang, sesuai [HANDOVER](HANDOVER_AND_FIELD_LOGIC.md). Tidak ada rilis otomatis atau sentuhan lantai.
- **Retry**: reset `has_mustika` adalah reset logis aturan, **bukan perintah membuka katup** dan bukan bukti objek sudah tidak dipegang. **KEPUTUSAN DIPERLUKAN**: prosedur wasit/operator, konfirmasi penanganan objek fisik dan rekonsiliasi state sebelum Resume; jangan mengizinkan ambil blok karena flag saja telah kosong.
- **Retensi pneumatik**: posisi spool double-solenoid bertahan tidak membuktikan beban tertahan pada kebocoran/hilang tekanan. Pernyataan retensi pada tabel tipe katup adalah asumsi bersyarat yang **BELUM TERVERIFIKASI**; pemilik hardware harus menetapkan rangkaian katup/check valve/retensi mekanis, pressure-loss response dan jalur pemutusan E-Stop. Tidak boleh mengklaim firmware menjamin blok tidak jatuh.
- **LIFT_SAFE**: konfirmasi timer bukan pengukuran posisi fisik. **KEPUTUSAN DIPERLUKAN**: sensor/validasi yang membuktikan lift aman; selama belum terverifikasi, pertahankan pembatasan gerak, jangan menaikkan kecepatan hanya karena timer selesai.
- **BOOT**: SD logger bukan sensor kendali kritis. **KEPUTUSAN DIPERLUKAN**: kebijakan degradasi SD/IMU/feedback yang belum tersedia per milestone; SD/host opsional tidak boleh membuat loop menunggu tanpa batas. Dukungan feedback target harus dibedakan dari prototipe open-loop.

Keputusan ini tidak membatalkan ADR LOCKED; implementasi terdampak **BLOCKED** sampai resolusi dicatat dan disetujui. Buktikan lewat fault tests dan SOP [TEST](TEST_AND_CALIBRATION.md), bukan redaksi saja.

## 3. Alur Makro Semi-Otomatis & Pembatalan Instan

Setiap makro dijalankan oleh `tr_mission` (ROS 2) atau cadangan ringan di Teensy dengan aturan **Instant Manual Override** (gerakan stick di luar *deadzone* seketika membatalkan navigasi dan mengembalikan kendali ke operator, sementara gripper tetap pada posisi aman):

1. **Makro E-Trip (Target 3 Earth Block)**:
   `GOTO(Storage)` $\rightarrow$ `ALIGN` $\rightarrow$ `LOOP 3x (GRAB_EARTH -> LIFT_SAFE)` $\rightarrow$ `GOTO(Kaki Ramp)` $\rightarrow$ `RAMP_ASCEND(Transfer Area)` $\rightarrow$ `RELEASE_FLOOR` $\rightarrow$ `REVERSE_EXIT(Turun Ramp lurus tanpa berputar)`.
2. **Makro S-Trip (Target 3 Sky Block)**:
   `GOTO(Koridor Barat)` $\rightarrow$ `GOTO(Grid Sky Block — prioritas 5 sel sisi sendiri)` $\rightarrow$ `LOOP 3x (ALIGN_CELL -> GRAB_SKY vertikal -> LIFT_SAFE)` $\rightarrow$ `GOTO(Kaki Ramp)` $\rightarrow$ `RAMP_ASCEND(Transfer Area)` $\rightarrow$ `RELEASE_FLOOR`.
3. **Makro Mustika Trip** *(Hanya dipicu manual operator setelah Sanctuary Mandate tercapai)*:
   Verifikasi `block_count == 0` $\rightarrow$ `GOTO(Mustika Pillar)` $\rightarrow$ `GRAB_MUSTIKA` $\rightarrow$ `GOTO(Kaki Ramp)` $\rightarrow$ `RAMP_ASCEND(Transfer Area)` $\rightarrow$ `HANDOVER_ARMED` (berhenti dan menunggu konfirmasi tahan tombol operator).

---

## 4. Matriks Failure Mode and Effects Analysis (FMEA)

| No | Mode Kegagalan (*Failure Mode*) | Penyebab Umum | Dampak Potensial di Lapangan | Deteksi Software | Respons Mitigasi Wajib |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1** | **1 atau lebih STM32 Slave putus / *hang*** | Kabel UART longgar, brownout motor, atau *lockup* STM32. | Robot berputar tak terkendali karena 2 roda mendorong 1 roda mati. | Teensy mendeteksi paket `0xBB` *stale* ($> 50\text{ ms}$). | Teensy masuk `FAILSAFE_STOP`, kirim target kecepatan `0` ke semua Slave, bunyikan pola alarm buzzer. |
| **2** | **Bus I2C AS5600 macet (*bus hang*)** | Interferensi elektromagnetik (EMI) motor DC menarik garis SDA/SCL rendah. | Loop steering STM32 membeku, roda terkunci di sudut salah. | Timeout transaksi I2C di `slave/` ($< 2\text{ ms}$) atau pembacaan status magnet tidak valid. | Jalankan *I2C bus recovery* (9 clock pulsa pada SCL + STOP). Jika pada mode **Hybrid**, langsung *fallback* sementara ke encoder kuadratur dan naikkan bit `as5600_ok = 0`. Jika AS5600 murni gagal berulang, matikan motor modul tersebut. |
| **3** | **Sinyal joystick putus saat datar vs saat di Ramp** | Interferensi RF arena (Rule 11.10) atau baterai kontroler habis. | Robot melaju liar keluar batas atau meluncur mundur jatuh dari Ramp $600\text{ mm}$. | Timeout paket USB Host `USBHost_t36` ($> 150\text{--}200\text{ ms}$). | Masuk `FAILSAFE_STOP`. Di lantai datar: hentikan roda halus (*slew down*). **Di Ramp**: tahan pengereman motor (*active brake / zero velocity PID*) dan kunci steering lurus/silang agar robot tidak menggelinding turun. |
| **4** | **Kabel USB laptop / `micro_ros_agent` putus** | Kabel tertarik saat tes atau agent ROS 2 *crash*. | Robot berhenti mendadak jika bergantung pada ROS 2. | Ping micro-ROS gagal / timeout `/cmd_vel` ($> 200\text{ ms}$). | Teensy membatalkan makro ROS 2, mengenolkan `/cmd_vel`, berpindah ke `IDLE_READY` tanpa restart, dan kendali joystick manual + gripper tetap bekerja normal $100\%$. |
| **5** | **Tombol E-Stop fisik ditekan lalu dilepas** | Situasi bahaya atau instruksi wasit (Rule 12.2). | Robot melonjak mendadak (*surge*) saat E-Stop ditarik jika target lama masih tersimpan. | `PIN_ESTOP_SENSE` aktif. | Masuk `ESTOP_LATCHED`, hapus seluruh setpoint kecepatan dan makro, pertahankan *safe state* pneumatik. Wajib butuh stick netral + tombol *Re-Arm* untuk jalan lagi. |
| **6** | **IMU `BNO055` *drift* / error I2C** | Getaran benturan, kalibrasi magnetik terganggu, atau kabel I2C goyang. | Arah *field-centric* melenceng dan *heading hold* memutar robot tanpa henti. | Timeout I2C `Wire1`, nilai NaN, atau laju perubahan *yaw* tidak masuk akal. | Matikan *heading hold* otomatis, sediakan tombol *toggle* cepat ke **Robot-Centric Mode** (fallback manual murni), serta tombol *Reset Yaw Zero* bagi operator. |
| **7** | **Blok gagal terjepit / sensor gripper tidak aktif** | Posisi robot meleset beberapa sentimeter atau tekanan angin pneumatik turun. | Blok jatuh saat diangkat/berjalan (*Failure* Earth Block atau *Forced Retry* Sky Block). | Sensor `PIN_SNS_BLOCK_DETECT` tidak aktif setelah timer `ENGAGE` habis. | Batalkan kenaikan ke `LIFT_SAFE`, jangan tambah `block_count`, kembali ke `PREPARE`, dan beri peringatan buzzer ke operator untuk koreksi manual. |
| **8** | **Proyeksi robot mendekati batas Transfer Area ($x > 2500\text{ mm}$)** | Operator terlambat mengerem atau *drift* odometri. | Pelanggaran area Level 1 $\rightarrow$ *Forced Retry* (Rule 4.3.1, 6.1.1). | Pose + *footprint* dinamis melewati garis batas virtual. | Potong komponen kecepatan ke arah Level 1 menjadi $0$; bunyikan peringatan *beep* cepat; izinkan hanya gerakan mundur atau sejajar batas. |
| **9** | **Teensy brownout / restart di tengah match** | Lonjakan arus serentak motor + solenoid menurunkan tegangan sumber. | Robot kehilangan pose odometri dan hitungan blok. | Siklus `BOOT` terdeteksi di tengah penggunaan. | Langsung masuk `HOMING_INIT` (cepat jika pakai AS5600), pertahankan posisi katup jepit aman (*double solenoid*), dan operator dapat memakai tombol penyesuaian manual hitungan blok (`+1`/`-1`) atau memicu `RETRY_HOLD`. |
| **10** | **Wasit memanggil Forced Retry saat bawa Mustika** | Pelanggaran di area bersama atau Mustika terjatuh (Rule 5.1.3, 6.2). | Robot mencoba serah-terima Mustika yang sudah dicabut wasit. | Operator memicu `RETRY_HOLD`. | Reset `has_mustika = false`, buka kunci pengambilan blok kembali, batalkan makro Mustika, dan siapkan reset pose di Start/Retry Zone. |