# Referensi Arsitektur & Cara Kerja Robot — Swerve 3 Roda (ROS 2 + micro-ROS)

Dokumen ini menjelaskan cara kerja menyeluruh sistem pemrograman **Transporter Robot (TR)** untuk **ABU Robocon 2027** pada dua fokus utama: **Navigasi Swerve 3 Roda** dan **Kontrol Gripper (Solenoid/Pneumatik)**.

Dokumen ini disusun agar kamu memahami cara kerja tiap subsistem secara utuh, sekaligus menjadi acuan desain teknis bagi *coding agents* selain aturan ketat di `AGENTS.md`.

## 1. Gambaran Besar Arsitektur (*Standalone-First & SBC-Ready*)

Karena saat ini pengembangan ROS 2 berjalan di **laptop (Arch Linux + Distrobox, ROS 2 Humble)** dan belum ada Mini PC/SBC yang terpasang di robot, sistem dirancang dengan pendekatan **Standalone-First & SBC-Ready**:

1. **Lapisan Rendah — 3 Unit STM32 (`slave/`)**:
   Masing-masing modul roda swerve memiliki satu STM32 sendiri. Fokusnya adalah kontrol motor yang sangat cepat dan konsisten: PID posisi steering ($500\text{ Hz}$), pembacaan dan PID kecepatan drive ($100\text{ Hz}$), pembacaan sensor sudut, serta *watchdog* otomatis yang mematikan motor jika sinyal dari Teensy berhenti.

2. **Lapisan Kritis — Teensy 4.1 (`master/` + micro-ROS)**:
   Teensy adalah jantung operasional robot yang **tetap bekerja penuh meskipun tidak tersambung ke laptop**. Teensy membaca joystick langsung lewat USB Host (dongle), membaca IMU (`BNO055`), menjalankan kinematika 3 roda swerve, mengendalikan **katup solenoid/pneumatik gripper**, menegakkan seluruh interlock aturan lomba, sekaligus bertindak sebagai node micro-ROS `swerve_base` ketika dihubungkan ke laptop atau SBC.

3. **Lapisan Tinggi — ROS 2 di Laptop (Siap Pindah ke SBC Onboard)**:
   Saat kabel USB Teensy terhubung ke laptop, ROS 2 menerima odometri dan IMU dari Teensy untuk menjalankan EKF (`robot_localization`), visualisasi RViz2, rekaman data `rosbag2`, serta pengembangan Nav2 dan makro semi-otomatis.

   * **Jika nanti dipasang Mini PC/SBC di robot**: Cukup pindahkan kabel USB Teensy dari laptop ke SBC; seluruh node ROS 2 langsung bisa ikut bertanding di lapangan.

   * **Jika saat hari lomba tetap tanpa SBC**: Laptop dilepas sebelum match (kepatuhan Rule 11.8), sementara robot tetap bertanding menggunakan jalur kendali mandiri di Teensy (manual + *field-centric* + *heading hold* + *state machine* gripper + makro ringan di Teensy).

### Tiga Tingkat Cadangan (*Fallback*)

* **Tingkat 0 (Manual Penuh di Teensy)**: Joystick $\rightarrow$ Kinematika Teensy $\rightarrow$ 3 STM32 + tombol langsung solenoid gripper.

* **Tingkat 1 (Manual + Bantuan di Teensy)**: Ditambah *field-centric drive*, *heading hold*, *snap-to-angle*, *slew rate*, optimasi sudut, dan interlock gripper.

* **Tingkat 2 (Semi-Otomatis ROS 2 / Makro)**: Navigasi holonomik Nav2 dan makro satu tombol yang seketika batal saat stick joystick digerakkan.

## 2. Cara Kerja Penggerak Swerve 3 Roda (`master/` & `slave/`)

### 2.1 Mengapa Swerve 3 Roda Cocok untuk Robocon 2027

Swerve 3 roda adalah penggerak **holonomik penuh**: robot bisa maju, mundur, menyamping (*strafe*), miring, dan berputar secara independen pada saat bersamaan. Di lapangan Robocon 2027, manfaat terbesarnya adalah:

* **Masuk dan keluar Transfer Area tanpa berputar**: Transfer Area berukuran sempit ($1000\text{ mm} \times 1000\text{ mm}$) di ketinggian $600\text{ mm}$ di puncak ramp. Robot cukup naik lurus dari utara, menyerahkan objek ke timur (arah BR), lalu langsung mundur lurus tanpa perlu putar balik.

* **Penyelarasan gripper yang presisi**: Robot dapat bergeser menyamping perlahan di depan Storage Area atau grid $5 \times 5$ Sky Block sembari menjaga arah hadap gripper tetap lurus.

### 2.2 Kinematika 3 Roda (*Inverse Kinematics*)

Tiap modul $i \in \{1, 2, 3\}$ berada pada koordinat $(r_{ix}, r_{iy})$ relatif terhadap pusat robot (`base_link`). Untuk perintah kecepatan tubuh robot $(v_x, v_y, \omega_z)$ dalam standar REP-103 ($+x$ maju, $+y$ kiri, $+\omega_z$ berlawanan jarum jam), kecepatan vektor masing-masing modul dihitung dengan:

$$
v_{ix} = v_x - \omega_z \cdot r_{iy}
$$

$$
v_{iy} = v_y + \omega_z \cdot r_{ix}
$$

Besar kecepatan roda $v_i$ dan target sudut steering $\alpha_i$ adalah:

$$
v_i = \sqrt{v_{ix}^2 + v_{iy}^2}, \quad \alpha_i = \text{atan2}(v_{iy}, v_{ix})
$$

Agar gerakan swerve halus, efisien, dan aman membawa 3 tumpukan blok, Teensy menerapkan tiga pengaman gerak:

1. **Optimasi Sudut** $180^\circ$: Jika selisih sudut target terhadap sudut steering terukur lebih dari $90^\circ$, sistem membalik tanda kecepatan motor drive ($v_i \rightarrow -v_i$) dan menggeser target sudut sebesar $180^\circ$. Modul tidak pernah perlu memutar lebih dari $90^\circ$ dan robot bisa langsung berbalik arah seketika.

2. **Cosine Velocity Scaling**: Kecepatan roda dikalikan dengan $\cos(\Delta \alpha_i)$ (di mana $\Delta \alpha_i$ adalah error sudut steering). Ketika roda belum menghadap ke arah yang benar, dorongan motor drive otomatis diredam sehingga ketiga roda tidak saling menarik dan tidak selip.

3. **Desaturasi & Slew Rate Limiter**: Jika satu modul melebihi batas kecepatan maksimum, seluruh modul dikecilkan proporsional agar arah gerak tetap lurus. Laju perubahan akselerasi juga dibatasi agar guncangan mendadak tidak menjatuhkan blok.

### 2.3 Strategi Sensor Steering: AS5600 vs Hybrid (AS5600 + Encoder Kuadratur)

Karena modul swerve sedang bertransisi dari encoder kuadratur + reed switch ke sensor magnetik absolut **AS5600**, ada dua pilihan arsitektur di `slave/`:

* **Opsi A — AS5600 Murni (Lebih Sederhana)**:

  * Sudut poros roda dibaca langsung dari AS5600 ($12\text{-bit}$, resolusi $\approx 0.088^\circ$) melalui bus I2C.

  * **Kelebihan**: Tidak butuh homing reed switch sama sekali, kabel lebih sedikit, dan sudut langsung mencerminkan poros output roda (bebas akumulasi *backlash* gir).

  * **Hal yang wajib dijaga di software**: Bus I2C harus dijalankan cepat ($400\text{ kHz}$) dan wajib dilengkapi *timeout* serta prosedur *I2C bus recovery* karena interferensi elektromagnetik motor DC bisa membuat bus I2C macet.

* **Opsi B — Hybrid AS5600 + Encoder Kuadratur (Paling Optimal untuk Performa Tinggi)**:

  * **Saat Boot / Inisialisasi**: STM32 membaca sudut absolut dari **AS5600** untuk langsung menetapkan posisi nol awal (*instant zeroing*) bagi penghitung encoder kuadratur—**tidak perlu lagi rutinitas homing putar mencari reed switch**.

  * **Saat Operasi Real-Time (**$500\text{ Hz}$**)**: Loop PID steering membaca **encoder kuadratur** pada motor (via timer hardware/interrupt STM32) yang sangat cepat, rendah *latency*, tahan noise EMI, dan memberikan turunan ($D$) yang jauh lebih bersih.

  * **Koreksi Berkala**: Ketika robot diam sesaat, nilai AS5600 dapat dipakai untuk memeriksa apakah ada *slip* atau *backlash* mekanik serta mereset penyimpangan halus.

### 2.4 Encoder Drive, PID, & Odometri Roda (*Forward Kinematics*)

* **Transisi Encoder Drive**: Encoder roda drive saat ini sedang dipasang di modul swerve. Selama kalibrasi belum final, mode operasi normal tetap *open-loop* PWM agar kendali joystick tidak terganggu, sedangkan *closed-loop velocity PID* (`Feedforward + PI`) diuji terlebih dahulu lewat Web Serial PID Tuner (`tuning-bridge/` + `swerve-pid-tuner.html`). Setelah gain stabil pada beban lantai nyata, operasi normal dapat beralih ke perintah satuan fisik ($\text{rps}$ atau $\text{m/s}$).

* **Odometri Roda**: Tiap STM32 mengirim balik sudut steering terukur ($\alpha_{i,\text{meas}}$) dan jumlah tick drive kumulatif bertanda ($T_i$) ke Teensy bersama validasi CRC. Dari perpindahan linear tiap roda per siklus $\Delta t$, Teensy memproyeksikan kembali kecepatan tiap roda:

$$
v_{ix} = v_{i,\text{meas}} \cos(\alpha_{i,\text{meas}}), \quad v_{iy} = v_{i,\text{meas}} \sin(\alpha_{i,\text{meas}})
$$

Untuk geometri 3 roda yang simetris terhadap pusat robot, kecepatan tubuh robot dihitung dengan merata-ratakan ketiga modul:

$$
v_x = \frac{1}{3} \sum_{i=1}^{3} v_{ix}, \quad v_y = \frac{1}{3} \sum_{i=1}^{3} v_{iy}, \quad \omega_z = \frac{1}{3} \sum_{i=1}^{3} \frac{r_{ix} v_{iy} - r_{iy} v_{ix}}{r_{ix}^2 + r_{iy}^2}
$$

*(Jika jarak atau sudut antar modul tidak simetris sempurna, perhitungan menggunakan matriks pseudoinverse konstan yang dihitung sekali saat startup).* Data ini diterbitkan ke ROS 2 pada `/wheel/odom` sekaligus bisa dipakai langsung untuk estimasi posisi internal di Teensy.

## 3. Cara Kerja Navigasi & Lokalisasi (ROS 2 + Jalur Mandiri)

### 3.1 Lokalisasi Inti & Sensor Tambahan Opsional

* **Lokalisasi Inti (Wajib — Encoder Swerve + IMU `BNO055`)**:
  Di ROS 2, node EKF 2D (`robot_localization` pada $50\text{ Hz}$) menggabungkan kecepatan linear $(v_x, v_y)$ dari `/wheel/odom` dengan orientasi *yaw* dan kecepatan sudut dari `/imu/data` untuk menghasilkan `/odometry/filtered` dan transformasi `odom` $\rightarrow$ `base_footprint`.

* **Kompensasi Tanjakan Ramp**:
  Ramp memiliki panjang $3500\text{ mm}$ dan ketinggian $600\text{ mm}$ (kemiringan $\approx 9.7^\circ$). Karena $\cos(9.7^\circ) \approx 0.986$, jarak tempuh roda di tanjakan lebih panjang sekitar $1.4\%$ dari proyeksi horizontal. Sudut *pitch* IMU dipakai untuk mengenali kondisi di atas ramp dan mengoreksi estimasi jarak.

* **Layer Relokalisasi Opsional (Rencana — ToF / 2D LiDAR)**:
  Karena sensor eksternal masih dalam tahap rencana, arsitektur navigasi tidak boleh bergantung mutlak padanya. Namun jika nanti dipasang:

  * **Sensor ToF**: Sangat cocok dipakai untuk *wall-following* di Koridor Barat (lebar $1500\text{ mm}$), penjaga tepi di Ramp (lebar $1000\text{ mm}$ tanpa pagar samping), dan reset *drift* odometri terhadap **Dinding Samping L1** (tinggi $600\text{ mm}$, rata di $x = 2500\text{ mm}$ sisi Merah).

  * **2D LiDAR**: Dapat langsung dihubungkan ke lapisan lokalisasi global (AMCL / *scan matching*) terhadap peta lapangan $11000 \times 11000\text{ mm}$ tanpa mengubah firmware Teensy.

### 3.2 Kendali Semi-Otomatis & Navigasi Holonomik

* **Prioritas Joystick (Teensy USB Host + `twist_mux`)**:
  Joystick yang terhubung lewat dongle ke USB Host Teensy adalah penguasa tertinggi. Saat operator menggerakkan stick keluar *deadzone*, Teensy langsung mengambil kendali roda dan mengirim sinyal `/tr/joy_override` ke ROS 2 agar Nav2 dan makro langsung batal dengan aman.

* **Bantuan Operator (*Field-Centric* & *Heading Hold*)**:
  Berjalan di Teensy menggunakan sudut *yaw* dari IMU sehingga arah dorong stick kiri selalu konsisten terhadap arah lapangan, bukan arah hadap badan robot. Saat stick rotasi netral, PID *yaw* menahan arah hadap robot agar tidak melenceng saat melewati sambungan lantai atau tanjakan ramp.

* **Navigasi Holonomik Nav2 (MPPI Omni)**:
  Saat dijalankan dari ROS 2, kontroler MPPI mode Omni merencanakan kecepatan $(v_x, v_y, \omega_z)$ secara serentak dengan dua profil: **mode jelajah** (cepat untuk koridor) dan **mode docking** (presisi untuk Storage, Grid Sky Block, Ramp, dan Transfer Area).

* **Pagar Virtual & Footprint Dinamis**:
  Peta zona terlarang (*keep-out mask*) memblokir area lawan dan seluruh area Level 1 di luar Transfer Area. Ukuran *footprint* robot membesar otomatis saat gripper memanjang agar proyeksi vertikal bagian terluar robot tetap tertahan di $x \le 2500\text{ mm}$ (sisi Merah).

### 3.3 Peta Koordinat Lapangan Referensi (Sisi Merah, satuan mm)

Titik asal $(0, 0)$ berada di pojok kiri-bawah lapangan. Untuk sisi **Tim Biru**, software melakukan cermin horizontal $x' = 11000 - x$ dan orientasi $\theta' = 180^\circ - \theta$:

| Area / Landmark | Koordinat Sisi Merah (mm) | Catatan Logika Navigasi | 
| ----- | ----- | ----- | 
| **Start / Retry Zone** | $x: 0\text{--}700$ & $800\text{--}1500,\; y: 0\text{--}700$ | Titik pose awal dan titik reset saat Retry. | 
| **Storage Area** | $x: 0\text{--}2000,\; y: 10000\text{--}11000$ | Lokasi awal 20 Earth Block (maks tumpuk 2). Jarak ke Transfer Area $\approx 7\text{ m}$. | 
| **Koridor Barat** | $x: 0\text{--}1500$ | Lorong sempit antara pagar luar dan ramp (sisa $\approx 250\text{ mm}$ per sisi saat ekspansi). | 
| **Ramp** | $x: 1500\text{--}2500,\; y: 4700\text{--}8200$ | Naik ke arah $-y$ setinggi $600\text{ mm}$ ($9.7^\circ$), tanpa pagar samping. Wajib *heading hold* dan batas kecepatan. | 
| **Transfer Area** | $x: 1500\text{--}2500,\; y: 3700\text{--}4700,\; z = 600$ | Masuk dari utara, serah ke timur, mundur keluar tanpa berputar. Pagar virtual keras di $x \le 2500\text{ mm}$. | 
| **Grid Sky Block** | $x: 5000\text{--}6000,\; y: 750\text{--}1750$ | Grid $5 \times 5$ ($200\text{ mm}$/sel), pusat sel $(5100+200i,\; 850+200j)$ untuk $i+j$ genap kecuali $(2,2)$. Jarak $\approx 16\text{ m}$. | 
| **Mustika Pillar** | Pusat $(5500, 9750)$, tinggi $500\text{ mm}$ | Pusat bola pada ketinggian $\approx 554\text{ mm}$, puncak bola $\approx 659\text{ mm}$ dari lantai. | 

## 4. Cara Kerja Sistem Gripper Solenoid / Pneumatik (Teensy `master/`)

### 4.1 Karakteristik Software untuk Aktuator Solenoid/Pneumatik

Berbeda dari motor DC atau servo yang dikendalikan secara kontinu dengan PID posisi, katup solenoid/pneumatik bersifat **diskret** (memanjang/memendek, menjepit/melepas) dan memiliki jeda respons mekanik akibat pengisian udara. Oleh karena itu, firmware gripper di Teensy dirancang berbasis ***Non-Blocking Finite State Machine*** **(FSM)**:

* **Tanpa `delay()`**: Setiap transisi katup (misalnya membuka jepit, mendorong silinder, lalu mengangkat) dipantau dengan pengatur waktu non-blocking (`state_timer`) yang berjalan sejajar dengan loop swerve $100\text{--}200\text{ Hz}$ sehingga roda tetap responsif.

* **Verifikasi Sensor (Jika Tersedia) + Timeout Aman**: Jika silinder memakai *reed switch* ujung langkah atau sensor keberadaan blok (limit switch / IR / ToF), FSM menunggu konfirmasi sensor sebelum melangkah ke state berikutnya. Jika sensor tidak aktif melewati batas waktu (*timeout*), FSM menghentikan urutan dengan aman dan memberi tanda peringatan ke operator.

* **Integrasi ke ROS 2**: Teensy memublikasikan status FSM, posisi katup, dan jumlah blok ke `/tr/gripper/state`, serta dapat menerima perintah aksi dari `/tr/gripper/cmd` (saat makro ROS 2 aktif) maupun langsung dari tombol joystick USB Host.

### 4.2 Profil Penanganan 3 Objek Lomba

* **Earth Block (**$350\text{ mm}$**,** $\approx 600\text{ g}$**)**: Dapat dibawa hingga 3 blok per perjalanan ($\approx 1.8\text{--}2.2\text{ kg}$). Jika menyentuh lantai di luar Storage/Transfer/Building Spot berakibat *Failure* (blok dibuang).

* **Sky Block (**$200\text{ mm}$**,** $\approx 220\text{ g}$**, dua warna)**: Pengambilan di grid $5 \times 5$ wajib vertikal/terarah agar tidak menyenggol blok tetangga keluar grid (menyenggol blok keluar tanpa diangkat berakibat *Forced Retry*).

* **Mustika (Bola** $\varnothing \approx 210\text{ mm}$**,** $260\text{--}280\text{ g}$**)**: Diambil dari pilar setinggi $500\text{ mm}$ setelah *Sanctuary Mandate* terpenuhi (minimal 2 menara utuh berdiri bersamaan, minimal 1 di area bersama). **Wajib serah-terima langsung ke BR** di Transfer Area tanpa menyentuh lantai.

### 4.3 Alur State Machine & Interlock Wajib Gripper

Urutan dasar setiap siklus ambil-kirim adalah:
`IDLE_EMPTY` $\rightarrow$ `PREPARE` (buka jepit & atur ketinggian) $\rightarrow$ `ENGAGE` (aktuasi solenoid jepit + timer/verifikasi) $\rightarrow$ `LIFT_SAFE` (naikkan ke posisi bawa aman) $\rightarrow$ `CARRYING_LOCKED` $\rightarrow$ `RELEASE` (lepas ke lantai Transfer Area atau *direct handover* Mustika).

Seluruh interlock aturan berikut dikunci langsung di Teensy:

1. **Kunci Batas 3 Blok**: Penghitung blok bertambah saat tahap `ENGAGE` terverifikasi. Jika hitungan $= 3$, tombol/perintah ambil blok otomatis ditolak.

2. **Larangan Campur Blok dan Mustika**: Pengambilan Mustika terkunci jika hitungan blok $> 0$; pengambilan blok terkunci jika status Mustika aktif.

3. **Interlock Posisi Bawa Aman (*Zero-Floor-Touch*)**: Selama membawa blok, katup/mekanisme angkat dikunci di posisi atas dan kecepatan robot dibatasi hingga status `CARRYING_LOCKED` aktif agar blok tidak menyentuh lantai saat menanjak ramp $9.7^\circ$.

4. **Konfirmasi Ganda Serah-Terima Mustika**: Karena TR dan BR dilarang berkomunikasi (Rule 11.11), pelepasan katup saat membawa Mustika hanya terbuka ketika operator secara sadar menahan tombol rilis setelah memastikan BR sudah menopang bola.

5. **Mode Retry**: Mempertahankan posisi katup jepit dan hitungan blok (sesuai Rule 5.3.2), tetapi langsung mereset status Mustika dan membatalkan urutan otomatis.

## 5. Strategi Makro Semi-Otomatis (180 Detik)

Karena jarak E-Trip (Storage $\rightarrow$ Transfer Area, $\approx 7\text{ m}$) jauh lebih pendek dibanding S-Trip (Transfer Area $\rightarrow$ Grid Sky Block, $\approx 16\text{ m}$), dan satu *Complete Tower* butuh 2 Earth Block + 1 Sky Block, strategi optimal TR adalah **rasio 2 E-Trip berbanding 1 S-Trip** (membawa 3 blok tiap perjalanan = bahan untuk 3 menara utuh).

Makro dibagi menjadi empat tombol kerja cepat:

1. **E-Trip**: Menuju Storage $\rightarrow$ ambil hingga 3 Earth Block & kunci posisi aman $\rightarrow$ naik ramp ke Transfer Area $\rightarrow$ lepas blok $\rightarrow$ mundur lurus keluar ramp.

2. **S-Trip**: Menyusuri Koridor Barat ke Grid Sky Block $\rightarrow$ ambil 3 Sky Block dari sisi sendiri terlebih dahulu $\rightarrow$ kembali ke Transfer Area $\rightarrow$ lepas blok.

3. **Mustika Trip**: Diaktifkan manual oleh operator setelah *Sanctuary Mandate* terpenuhi $\rightarrow$ menuju Mustika Pillar $\rightarrow$ ambil bola $\rightarrow$ naik ke Transfer Area $\rightarrow$ tahan posisi serah-terima langsung menunggu konfirmasi tombol rilis operator.

4. **Mode Retry**: Membatalkan seluruh makro dan navigasi aktif tanpa melepas blok yang masih dipegang, lalu bersiap mereset pose saat robot diletakkan di Start/Retry Zone.

## 6. Tahapan Pengembangan Programming (Roadmap Berurutan)

Kerjakan berurutan dan pastikan setiap tahap selesai dengan robot yang tetap bisa dikendarai sebelum lanjut ke tahap berikutnya:

1. **Tahap 0 — Fondasi Kinematika & Protokol (`master/` & `slave/`)**:
   Satukan kelas kinematika 3 roda di `master/` sesuai REP-103, luluskan uji *round-trip* di PC, pastikan pemetaan UART Modul 1/2/3 ke `Serial5/4/3`, dan satukan header protokol UART.

2. **Tahap 1 — Upgrade Sensor & Closed-Loop `slave/`**:
   Selesaikan pemasangan **encoder drive** dan migrasi **AS5600** (atau mode hybrid AS5600 + encoder kuadratur), lakukan tuning PID steering ($500\text{ Hz}$) dan kecepatan drive ($100\text{ Hz}$) menggunakan Web Serial PID Tuner di lantai nyata, lalu aktifkan paket *feedback* (`slave` $\rightarrow$ `master`) dengan CRC dan perpendek *watchdog* ke $100\text{--}150\text{ ms}$.

3. **Tahap 2 — Kendali Manual Cerdas & Gripper Mandiri di Teensy (`master/`)**:
   Implementasikan *field-centric*, *heading hold*, *snap-to-angle*, *slew rate*, optimasi $180^\circ$, serta *state machine* non-blocking **gripper solenoid/pneumatik** beserta seluruh interlock aturan langsung di Teensy. Pada akhir tahap ini, robot sudah siap tanding secara mandiri (Tingkat 1).

4. **Tahap 3 — Koneksi micro-ROS & EKF di Laptop**:
   Aktifkan node `swerve_base` di Teensy (`/cmd_vel`, `/wheel/odom`, `/imu/data`, `/tr/gripper/state`) terhubung ke laptop Distrobox ROS 2 Humble. Jalankan EKF (`robot_localization`), uji jalan lurus $3\text{ m}$ dan kotak $1 \times 1\text{ m}$, ukur *drift* di RViz2, dan pastikan mencabut USB laptop tidak mengganggu kendali joystick.

5. **Tahap 4 — Navigasi Holonomik, Peta Lapangan, & Pagar Virtual**:
   Konfigurasi Nav2 MPPI Omni, peta koordinat Red/Blue, *keep-out mask* Transfer Area ($x \le 2500\text{ mm}$), dan mode ramp. Tambahkan layer sensor ToF atau 2D LiDAR apabila nanti sudah dipasang.

6. **Tahap 5 — Makro Semi-Auto & Uji Match 180 Detik**:
   Gabungkan navigasi dan gripper menjadi makro satu tombol dengan *instant manual override*. Lakukan simulasi match 180 detik penuh bersama BR (atau tiruan BR), rekam *rosbag2* untuk menganalisis waktu siklus terlama, serta uji skenario gagal (baterai turun, *retry*, dan *reconnect*).