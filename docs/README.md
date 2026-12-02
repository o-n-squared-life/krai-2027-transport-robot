# Documentation Map

Status seluruh dokumen di folder ini adalah **spesifikasi**, bukan bukti bahwa
firmware atau perilaku fisik sudah teruji. Untuk status implementasi, lihat
`.planning/STATE.md` dan bagian evidence di `docs/VERIFICATION.md`.

## Dokumen Aktif

| Dokumen | Pemilik kontrak | Baca ketika |
|---------|-----------------|-------------|
| `ARCHITECTURE.md` | Batas modul, dependensi, scheduler, data flow | Mendesain komponen atau package |
| `HARDWARE.md` | Target MCU, sensor, aktuator, geometri, dan hasil ukur | Menyentuh pin, driver, atau wiring |
| `PINOUT.md` | Mapping pin dan status verifikasi | Mengubah pin atau menambah periferal |
| `PROTOCOL.md` | Wire format Master-Slave dan diagnostik | Mengubah `shared/` atau parser |
| `MOTION.md` | Kinematika, kontrol, odometri, field-centric, fence | Mengubah gerak atau navigasi lokal |
| `NAVIGATION.md` | Lapangan, path model, Pure Pursuit, Nav2 | Membangun misi atau lintasan |
| `GRIPPER.md` | FSM, interlock, handover, Retry | Mengubah aktuasi atau aturan bawa |
| `SAFETY.md` | E-Stop, watchdog, fault response, re-arm | Mengubah jalur aman |
| `ROS2_INTERFACES.md` | Topik, QoS, TF, EKF, package boundary | Mengubah ROS 2 atau micro-ROS |
| `CONFIGURATION.md` | Schema, YAML kanonik, generator, unit | Menambah parameter atau tuning |
| `DEVELOPMENT.md` | Toolchain, build, test, dan larangan upload | Menyiapkan environment |
| `VERIFICATION.md` | Gate software/fisik, fault matrix, evidence | Menutup requirement atau fase |
| `OPERATIONS.md` | Bench, lantai, match, retry, dan checklists | Menjalankan robot |
| `TOOLING.md` | Web Serial, kalibrasi, path designer, log analyzer | Membangun tool pit |
| `TRACEABILITY.md` | Peta requirement ke fase dan dokumen | Audit cakupan |
| `adr/` | Keputusan arsitektur baru | Mengubah keputusan yang sudah dikunci |

## Dokumen Referensi Lama

File berikut dipertahankan sebagai sumber aturan lomba, fakta hardware, dan
riwayat keputusan. Struktur kode dan status prototipe di dalamnya **tidak boleh**
dijadikan target implementasi:

- `DECISIONS.md`
- `DEV_SETUP.md`
- `HANDOVER_AND_FIELD_LOGIC.md`
- `HARDWARE_MAPPING.md`
- `ICD_AND_PROTOCOLS.md`
- `OPERATOR_UX.md`
- `STATE_MACHINE_AND_FMEA.md`
- `SYSTEM_REFERENCE_AND_GUIDE.md`
- `TASK_BACKLOG.md`
- `TEST_AND_CALIBRATION.md`
- `TUNING_AND_TOOLS_SPEC.md`

Jika terjadi konflik, aturan lomba dan keselamatan tetap berlaku, tetapi kontrak
baru di daftar aktif yang menentukan bentuk implementasi.

## Aturan Perubahan Dokumen

- Jangan mengubah angka lapangan, pin, atau keputusan `LOCKED` tanpa bukti baru.
- Tandai nilai yang belum diukur sebagai `TBD`, bukan nilai contoh.
- Bedakan `spesifikasi`, `implementasi`, `software verified`, dan `physically verified`.
- Setiap perubahan perilaku harus menautkan requirement ID dan gate verifikasi.
