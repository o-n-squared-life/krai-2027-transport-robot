# Kontrak Serah-Terima TR–BR, Logika Lapangan & Footprint Dinamis

**Status**: spesifikasi target repo implementasi baru; bukan bukti fitur sudah tersedia atau teruji. [Router/GSD](../AGENTS.md) menentukan workflow; [pemilik kontrak](DEV_SETUP.md#document-ownership) menentukan detail yang dibaca sesuai tugas. Semua placeholder fisik tetap **BELUM TERVERIFIKASI** sampai ada hasil ukur.

Dokumen ini mendefinisikan logika pemrograman yang menjembatani aturan lapangan **ABU Robocon 2027 (Rulebook & Appendix V1.1)** dengan perilaku navigasi serta gripper **Transporter Robot (TR)**.

Fokus utamanya mencakup empat hal kritis: koordinasi fisik TR–BR tanpa komunikasi elektronik, tata letak pelepasan objek di Transfer Area, mekanisme pencerminan sisi Merah/Biru, serta pemodelan *TF Tree* dan *footprint* dinamis.

---

## 1. Kontrak Koordinasi Fisik TR–BR di Transfer Area (Tanpa Komunikasi)

Berdasarkan **Rule 11.11**, TR dan BR **dilarang keras** melakukan komunikasi elektronik, optik, maupun sinyal berkode selama pertandingan. Oleh karena itu, kerja sama TR dan BR disepakati melalui **kontrak geometri, zona waktu, dan posisi taruh baku** di dalam Transfer Area ($1000\text{ mm} \times 1000\text{ mm}$, ketinggian $z = 600\text{ mm}$).

### 1.1 Tata Letak Zona & *Drop Slot* di Transfer Area (Sisi Merah)
Area Transfer berada pada koordinat $x \in [1500, 2500]\text{ mm}$ dan $y \in [3700, 4700]\text{ mm}$, dengan akses TR dari sisi utara (ujung Ramp di $y = 4700\text{ mm}$) dan pembatas Level 1 terbuka di sisi timur ($x = 2500\text{ mm}$) tempat BR mengambil objek:

```text
                       Utara (Ujung Ramp, y = 4700 mm)
                   +-------------------------------------+
                   |        Jalur Masuk / Mundur TR      |
                   |     (TR masuk lurus tanpa putar)    |
   Barat           |                                     |           Timur
  (x = 1500 mm)    |      [ Slot A ]     [ Slot B ]      |   (x = 2500 mm — Batas L1)
  [Tepi Luar]      |      (Earth / Sky)  (Earth / Sky)   |     [Pintu Masuk BR]
                   |                                     |      === PAGAR VIRTUAL ===
                   |      [    Zona Handover Mustika   ] |
                   +-------------------------------------+
                      Selatan (Puncak Tangga, y = 3700 mm)
```

* **Syarat Poin Transfer (Rule 8.1)**: Setiap blok (Earth atau Sky) menghasilkan $5\text{ poin}$ (hanya sekali per blok) setelah dilepas TR dan berada **$100\%$ di dalam proyeksi vertikal $1000 \times 1000\text{ mm}$ Transfer Area**.
* **Aturan Penempatan Blok (Rule 4.4.3)**:
  * TR masuk lurus dari utara, berhenti pada pose *drop* yang memastikan seluruh sisi blok ($350\text{ mm}$ untuk Earth Block, $200\text{ mm}$ untuk Sky Block) masuk utuh di dalam kotak $1000 \times 1000\text{ mm}$ dengan margin aman minimal $50\text{ mm}$ dari tepi tangga ($y = 3700\text{ mm}$) dan tepi luar ($x = 1500\text{ mm}$).
  * Blok diletakkan condong ke sisi timur (dekat $x = 2500\text{ mm}$, namun tidak melampaui garis batas) agar mudah dijangkau oleh sensor dan gripper BR tanpa BR harus menjulur jauh.
  * Setelah solenoid melepas blok, TR segera mundur lurus ke utara (kembali menuruni Ramp) agar area benar-benar bersih bagi BR.
  * **Larangan Ambil Ulang**: Software makro TR dilarang mengambil kembali blok yang sudah diletakkan di Transfer Area.

### 1.2 Protokol *Direct Handover* Mustika (Rule 3.4.5 & 6.2)
Mustika ($\varnothing \approx 210\text{ mm}$) **tidak boleh menyentuh lantai** pada titik mana pun—jatuh berarti Mustika dibuang dari lapangan.

1. **Syarat Awal**: Operator memastikan secara visual bahwa **Sanctuary Mandate** sudah terpenuhi (minimal $2$ Complete Tower berdiri bersamaan, minimal $1$ di Shared Area) sebelum memicu pengambilan Mustika.
2. **Pose Serah-Terima Baku**: TR membawa Mustika ke titik koordinat serah-terima yang disepakati bersama tim BR di dalam Transfer Area, mengunci roda (*active brake*), dan mengarahkan gripper pada ketinggian *handover* yang sudah dikalibrasi dengan tinggi keranjang/penampung BR.
3. **Kontak Fisik yang Diizinkan (Rule 4.4.3)**: Sentuhan fisik antara bagian gripper TR dan penampung BR diperbolehkan selama titik kontak berada di dalam batas vertikal Transfer Area.
4. **Pelepasan Konfirmasi Ganda**: Firmware TR **tidak boleh melepas otomatis**. Operator TR melihat secara visual bahwa bola Mustika sudah sepenuhnya ditopang mekanisme BR, lalu menahan kombinasi tombol rilis (`R1` + Aksi Kanan selama $300\text{ ms}$) untuk membuka katup solenoid.
5. **Evakuasi Lurus**: Setelah bola lepas dan stabil di BR, TR langsung mundur lurus ke utara keluar dari Transfer Area.

---

## 2. Pemilihan Sisi Tim & Logika Pencerminan Lapangan (Red $\leftrightarrow$ Blue)

Lapangan ABU Robocon 2027 ($11000 \times 11000\text{ mm}$) simetris penuh terhadap garis tengah $x = 5500\text{ mm}$ (sisi Merah di kiri, sisi Biru di kanan). Agar tidak ada duplikasi daftar waypoint maupun peta halangan yang rawan salah ketik, seluruh koordinat disimpan dalam **satu sumber kebenaran berbasis Sisi Merah**, lalu dicerminkan secara matematis saat memilih Sisi Biru.

### 2.1 Rumus Pencerminan Koordinat & Orientasi
Untuk setiap titik $(x_{\text{red}}, y_{\text{red}})$, sudut orientasi $\theta_{\text{red}}$ (dengan $0^\circ$ mengarah ke $+x$ timur dan $90^\circ$ mengarah ke $+y$ utara), serta batas pagar virtual:

$$x_{\text{blue}} = 11000 - x_{\text{red}}$$

$$y_{\text{blue}} = y_{\text{red}}$$

$$\theta_{\text{blue}} = \text{wrap}_{[-180^\circ, 180^\circ]}(180^\circ - \theta_{\text{red}})$$

### 2.2 Perbandingan Titik Kunci Red vs Blue (dalam mm)

| Landmark / Batas | Sisi Merah (`RED`) | Sisi Biru (`BLUE`) | Catatan Navigasi |
| :--- | :--- | :--- | :--- |
| **Start/Retry Zone (1 & 2)** | $x: 0\text{--}700$ & $800\text{--}1500,\; y: 0\text{--}700$ | $x: 10300\text{--}11000$ & $9500\text{--}10200,\; y: 0\text{--}700$ | Titik inisialisasi pose awal & reset Retry. |
| **Storage Area** | $x: 0\text{--}2000,\; y: 10000\text{--}11000$ | $x: 9000\text{--}11000,\; y: 10000\text{--}11000$ | Lokasi 20 Earth Block. |
| **Koridor Samping** | $x: 0\text{--}1500$ (Koridor Barat) | $x: 9500\text{--}11000$ (Koridor Timur) | Lebar lorong $1500\text{ mm}$. |
| **Ramp ($3500 \times 1000$)** | $x: 1500\text{--}2500,\; y: 4700\text{--}8200$ | $x: 8500\text{--}9500,\; y: 4700\text{--}8200$ | Naik ke arah $-y$ setinggi $600\text{ mm}$ ($9.7^\circ$). |
| **Transfer Area** | $x: 1500\text{--}2500,\; y: 3700\text{--}4700$ | $x: 8500\text{--}9500,\; y: 3700\text{--}4700$ | $z = 600\text{ mm}$. |
| **Pagar Virtual Keras L1** | Wajib $x_{\max,\text{proj}} \le 2500$ | Wajib $x_{\min,\text{proj}} \ge 8500$ | Diukur dari proyeksi ujung terluar *footprint*. |
| **Dinding L1 (Relokalisasi)** | Garis vertikal $x = 2500$ | Garis vertikal $x = 8500$ | Tinggi $600\text{ mm}$, rata, referensi terbaik ToF. |
| **Grid Sky Block ($5 \times 5$)** | Prioritas kolom $i = 0, 1$, lalu $i = 2$ | Prioritas kolom $i = 4, 3$, lalu $i = 2$ | Area $x: 5000\text{--}6000,\; y: 750\text{--}1750$. |
| **Mustika Pillar** | Pusat $(5500, 9750)$ | Pusat $(5500, 9750)$ | Berada tepat pada garis tengah lapangan. |

### 2.3 Mekanisme Pemilihan Sisi Saat Pra-Match
* **Di ROS 2**: Melalui panggilan service `/tr/field/set_side` (`RED` atau `BLUE`), yang seketika memperbarui tabel waypoint, *keep-out mask* Nav2, serta meneruskan flag sisi ke Teensy.
* **Di Teensy Standalone (Tanpa Laptop)**: Disediakan sakelar pemilih fisik (*toggle switch*) atau kombinasi tombol saat `IDLE_READY` (dengan konfirmasi warna LED merah/biru) agar pagar virtual dan arah *field-centric* tetap akurat walaupun tanpa laptop.

---

## 3. Spesifikasi *TF Tree* & *Footprint* Dinamis (Rule 4.3.3, 11.5, 11.6)

Pelanggaran area pada ABU Robocon 2027 dinilai dari **proyeksi vertikal bagian mana pun dari robot** (termasuk gripper yang memanjang dan blok yang sedang dipegang). Sementara itu, ukuran TR berubah secara dinamis antara kondisi terlipat dan kondisi memanjang.

### 3.1 Hierarki *TF Tree* Baku (`tr_description`)

Diagram berikut adalah tampilan konteks; **pemilik kontrak TF adalah [ICD §4](ICD_AND_PROTOCOLS.md)**. `gripper_link`/wheel frames tidak otomatis fixed jika joint bergerak; **KEPUTUSAN DIPERLUKAN** pada model joint dan sumber state aktual. Pagar standalone menggunakan state lokal Teensy, bukan menunggu `/tr/gripper/state` dari host.
```text
map
 └── odom                      [Static TF atau Node Relokalisasi ToF/LiDAR opsional]
      └── base_footprint       [EKF robot_localization — PEMILIK TUNGGAL]
           └── base_link       [URDF — pusat rotasi sasis di atas lantai]
                ├── imu_link        [Posisi fisik IMU BNO055]
                ├── wheel_mod_1     [Posisi modul swerve 1: (rx1, ry1)]
                ├── wheel_mod_2     [Posisi modul swerve 2: (rx2, ry2)]
                ├── wheel_mod_3     [Posisi modul swerve 3: (rx3, ry3)]
                ├── gripper_link    [Titik acuan ujung proyeksi gripper]
                └── tof_array_link  [Opsional — jika sensor ToF dipasang]
```

### 3.2 Profil *Footprint* Dinamis (Teensy Pagar Virtual & Nav2 Costmap)
Sistem navigasi dan pagar virtual Teensy mengelola **tiga profil poligon *footprint*** yang berpindah otomatis mengikuti `grip_state` dari `/tr/gripper/state`:

| Profil Footprint | Kondisi Aktif (`grip_state`) | Dimensi Acuan Maksimal | Tujuan di Software |
| :--- | :--- | :--- | :--- |
| **`COMPACT` (Terlipat)** | `IDLE_EMPTY`, `HOMING_INIT`, transit kosong | $\le 700 \times 700\text{ mm}$ (Rule 11.5) | Memudahkan bermanuver cepat di Koridor Barat ($1500\text{ mm}$) dan meluncur masuk Ramp ($1000\text{ mm}$). |
| **`CARRY_BLOCKS` (Membawa Blok)** | `LIFT_SAFE`, `CARRYING_LOCKED` ($1\text{--}3$ blok) | Lebar dijaga $< 900\text{ mm}$ di Ramp; panjang mencakup proyeksi blok | Menambah margin aman terhadap tepi Ramp ($1000\text{ mm}$) dan mencegah blok menabrak pagar luar atau batas L1. |
| **`EXTENDED` (Ekstensi Gripper)** | `PREPARE`, `ENGAGE`, `RELEASE_FLOOR`, `HANDOVER_ARMED` | $\le 1400 \times 1000\text{ mm}$ (Rule 11.6) | Memperluas jarak henti pagar virtual di Transfer Area agar ujung gripper terluar **tidak pernah melewati garis** $x = 2500\text{ mm}$ (Red) atau $x = 8500\text{ mm}$ (Blue). |

### 3.3 Aturan Pagar Virtual pada Teensy (Berjalan Meskipun Tanpa ROS 2)
* Dengan mengetahui pose $(x, y, \theta)$ dan jarak terjauh poligon *footprint* aktif ke arah batas terlarang ($d_{\text{proj}}(\theta)$), Teensy memeriksa proyeksi terluar pada setiap siklus $100\text{ Hz}$:
  * Sisi Merah: $x_{\text{max}} = x + d_{\text{proj},+x}(\theta)$. Jika $x_{\text{max}} \ge 2500\text{ mm} - \text{margin}$, potong komponen $v_{x,\text{field}} > 0$ menjadi $0$.
  * Sisi Biru: $x_{\text{min}} = x - d_{\text{proj},-x}(\theta)$. Jika $x_{\text{min}} \le 8500\text{ mm} + \text{margin}$, potong komponen $v_{x,\text{field}} < 0$ menjadi $0$.
* Gerakan menjauh dari batas terlarang (mundur atau sejajar batas) tetap diizinkan penuh agar robot tidak pernah terjebak di tepi pagar virtual.