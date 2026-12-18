<div align="center">

# 🤖 Differential-Drive Robot with Top-Down Camera Obstacle Avoidance

**Arsitektur Sistem Robot Cerdas (RET502) • NIM 4222411022 (Ardiono)**

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy%20Jalisco-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic%208.11-F58113?style=for-the-badge&logo=gazebo&logoColor=white)
![OpenCV](https://img.shields.io/badge/Vision-OpenCV%20%2B%20ArUco-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)
![ESP32](https://img.shields.io/badge/Firmware-ESP32%20UDP-E7352C?style=for-the-badge&logo=espressif&logoColor=white)

*Dokumentasi lengkap sistem navigasi otonom, persepsi kamera overhead, penghindaran tabrakan dinamis, dan Digital Twin pada robot differential-drive **DT-14 Coast Guard ASV** di arena maritim $6.0\text{ m} \times 6.0\text{ m}$.*

</div>

---

## 📌 Daftar Isi
1. [Gambaran Umum Sistem](#-gambaran-umum-sistem)
2. [Arsitektur Perangkat Lunak & Hardware](#-arsitektur-perangkat-lunak--hardware)
3. [Peta Arena & Alur Misi 4 Tahap](#-peta-arena--alur-misi-4-tahap)
4. [Tampilan Monitoring & Hasil Capture Kamera](#-tampilan-monitoring--hasil-capture-kamera)
5. [Optimasi Navigasi & Hasil Pengujian](#-optimasi-navigasi--hasil-pengujian)
6. [Cara Menjalankan Simulasi (Otonom & Manual)](#-cara-menjalankan-simulasi-otonom--manual)
7. [Struktur Repositori](#-struktur-repositori)

---

## 🧭 Gambaran Umum Sistem

Proyek ini mengimplementasikan sistem robotika cerdas berbasis **ROS 2 Jazzy** untuk menyelesaikan misi maritim **Coast Guard ASV** menggunakan platform robot beroda diferensial **DT-14** (`robot_dt14`) di dalam simulator **Gazebo Harmonic** (`coast_guard_sim`).

Fitur utama yang telah diimplementasikan dan diuji:
* **Persepsi Kamera Overhead (`object_detector.py` & `aruco_tracker.py`):** Mendeteksi posisi 10 pasang bola gerbang (merah–hijau), objek misi 11–13 secara *realtime* via segmentasi HSV, serta melacak pose robot dengan *Ground Truth* atau marker ArUco (`DICT_4X4_50`).
* **Perencanaan Jalur Dinamis (`gate_navigator.py`):** Menggunakan pemilihan gerbang terdekat (*Greedy Nearest Neighbor*), algoritma **A\***, penghalusan kurva **Chaikin**, dan *replanning* cepat **$150\text{ ms}$** saat bola atau objek digeser secara langsung di Gazebo.
* **Gerakan Melengkung Halus (*Continuous Curvature*):** Menghilangkan gerakan patah-patah (*stop-and-spin*) dengan modulasi kecepatan linier kosinus kuadrat sehingga manuver belok terasa mulus dan $28.1\%$ lebih cepat.
* **Dukungan Penuh Simulasi & Robot Fisik (*Digital Twin*):** Mendukung simulasi murni (`sim.launch.py`), kendali manual/teleop (`mode:=manual`), serta sinkronisasi dengan robot fisik ESP32 via UDP (`real_twin.launch.py`).

---

## 🏗️ Arsitektur Perangkat Lunak & Hardware

<p align="center">
  <img src="assets/images/system_architecture.png" alt="Arsitektur Sistem DT-14 Coast Guard ASV" width="95%"/>
</p>

| Lapisan | Komponen Utama | Peran & Tanggung Jawab |
| :--- | :--- | :--- |
| **Simulasi & Dunia** | Gazebo Harmonic (`coast_guard_field.sdf`) | Menyediakan arena $6 \times 6\text{ m}$, fisika robot DT-14, kamera overhead $1280 \times 1280$, serta bola dengan redaman tinggi (`velocity_decay = 100.0`). |
| **Persepsi & Vision** | `object_detector.py`, `aruco_tracker.py`, `gt_pose.py` | Mengekstrak posisi gerbang & objek misi dari citra kamera serta menyediakan pose robot (`/robot/pose_gt` atau `/robot/pose_aruco`). |
| **Navigasi & Misi** | `gate_navigator.py`, `mission_manager.py`, `image_capture.py` | Menghitung lintasan A* + Chaikin, mengirim perintah `/cmd_vel`, mengelola status misi 7 tahap, dan menyimpan foto inspeksi ke `~/coast_guard_captures/`. |
| **Visualisasi** | RViz2 & OpenCV Floating HUD | Menampilkan model 3D robot, *planned path* kuning, dan overlay deteksi kamera secara bersih. |
| **Hardware (Opsional)** | `esp32_bridge.py` & `dt14_coast_guard_esp32.ino` | Jembatan UDP (port `8888`/`8889`) ke ESP32 untuk driver motor **L298N**, sensor IMU **GY-25**, dan **3 LED indikator** (Merah/Hijau/Biru). |

---

## 🗺️ Peta Arena & Alur Misi 4 Tahap

<p align="center">
  <img src="assets/images/arena_mission_map.png" alt="Peta Arena 6x6m dan Lintasan Misi 4 Tahap" width="80%"/>
</p>

Robot memulai misi dari sisi timur **Objek 13** menghadap ke utara, lalu bergerak berlawanan arah jarum jam (*counter-clockwise*) menuntaskan 4 tahap berikut:

| Tahap | Target Misi | Perilaku Robot di Simulasi |
| :---: | :--- | :--- |
| **1** | **10 Pasang Gerbang (`G01`–`G10`)** | Melintas tepat di tengah celah gerbang ($0.60\text{ m}$) dengan posisi bola **merah di kiri** dan **hijau di kanan**. Mampu *replan* otomatis dalam $150\text{ ms}$ jika bola digeser saat simulasi berjalan. |
| **2** | **Objek 11 (Kotak Biru)** | Bermanuver melewati sisi **luar** (*outer loop*) kotak biru ($0.50 \times 0.25\text{ m}$), lalu berhenti berdampingan selama $5\text{ detik}$ untuk pengambilan foto inspeksi. |
| **3** | **Objek 12 (Kotak Hijau)** | Bermanuver melewati sisi **dalam** (*inner loop*) kotak hijau ($0.50 \times 0.25\text{ m}$), lalu berhenti berdampingan selama $5\text{ detik}$ untuk pengambilan foto inspeksi. |
| **4** | **Objek 13 (3 Bola Biru — Finish)** | Menuju jajaran 3 bola biru dari arah barat dan berhenti presisi di depan bola tengah menghadap target. Foto gabungan hasil inspeksi otomatis dibuka dan disimpan. |

---

## 📸 Tampilan Monitoring & Hasil Capture Kamera

<p align="center">
  <img src="assets/images/tactical_hud_preview.png" alt="Overhead Tactical HUD Preview" width="48%"/>
  &nbsp;
  <img src="assets/images/hasil_capture_terbaru.png" alt="Hasil Capture Kamera Objek 11 dan 12" width="48%"/>
</p>

* **Kiri:** *Overhead Tactical HUD* menampilkan tata letak gerbang `G01`–`G10` pada tema *Coastal Beach Sand* ($6.0 \times 6.0\text{ m}$), indikator status LED, serta pose robot.
* **Kanan:** Contoh hasil ringkasan tangkapan kamera (`hasil_capture_terbaru.png`) yang menggabungkan inspeksi **Objek 11 (Biru)** dan **Objek 12 (Hijau)** beserta stempel waktu capture. Seluruh hasil arsip disimpan otomatis di `~/coast_guard_captures/`.

---

## 📊 Optimasi Navigasi & Hasil Pengujian

<p align="center">
  <img src="assets/images/curvature_control_plot.png" alt="Grafik Modulasi Kecepatan & Perbandingan Performa" width="95%"/>
</p>

Untuk mengatasi kendala sentakan *stop-and-spin* dan tabrakan saat bola digeser secara *realtime*, kendali kecepatan linier dimodulasi secara kontinu terhadap galat sudut hadap $\alpha$:

$$v = v_{\text{cmd}} \cdot \max\left(0.12,\; \cos^2\left(\frac{\text{clamp}(\alpha, -\pi, \pi)}{2}\right)\right), \qquad w = \text{clamp}(k_w \cdot \alpha,\; -w_{\max},\; w_{\max})$$

| Parameter Pengujian | Sebelum Optimasi | Sesudah Optimasi | Dampak |
| :--- | :---: | :---: | :--- |
| **Total Waktu Tempuh 10 Gerbang** | $68.4\text{ detik}$ | **$49.2\text{ detik}$** | **$28.1\%$ lebih cepat** & kurva mulus |
| **Latensi Replanning Dinamis** | $800\text{ ms}$ | **$150\text{ ms}$** | Bebas tabrakan saat bola digeser |
| **Radius Inflasi Rintangan Gerbang** | $0.10\text{ m}$ | **$0.18\text{ m}$** | *Clearance* aman $\ge 8\text{ cm}$ dari bodi robot |
| **Jarak Gelinding Bola Pasca Lepas** | $> 2.4\text{ meter}$ | **$0.00\text{ meter}$** | Bola diam seketika (`velocity_decay = 100.0`) |
| **Tingkat Keberhasilan Misi (5× Run)** | — | **$100\%$ ($5/5$ Run)** | Seluruh 4 tahap misi tuntas sempurna |

---

## 🚀 Cara Menjalankan Simulasi (Otonom & Manual)

### 1. Prasyarat & Build Workspace
Pastikan **Ubuntu 24.04**, **ROS 2 Jazzy**, dan **Gazebo Harmonic** sudah terpasang, lalu kompilasi paket `robot_dt14` dan `coast_guard_sim`:
```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_dt14 coast_guard_sim
source install/setup.bash
```

### 2. Menjalankan Simulasi Mode Otonom (Tanpa Robot Fisik)
Buka **Terminal 1**:
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch coast_guard_sim sim.launch.py localization:=ground_truth use_esp32:=false
```
Setelah jendela **Gazebo**, **RViz2**, dan **OpenCV Webcam** muncul, jalankan misi robot dari **Terminal 2**:
```bash
./start_robot.sh
# atau langsung via topik ROS 2:
ros2 topic pub --once /mission/command std_msgs/msg/String "{data: start}"
```

### 3. Menjalankan Simulasi Mode Manual (Teleop Keyboard)
Jika ingin mengendalikan robot secara manual tanpa navigator otonom (`gate_navigator.py` dimatikan):
```bash
# Terminal 1 — Jalankan simulasi dalam mode manual
ros2 launch coast_guard_sim sim.launch.py mode:=manual localization:=ground_truth

# Terminal 2 — Kendalikan robot menggunakan keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
> **Catatan:** Pada `mode:=manual`, fitur *capture* gambar otomatis tetap aktif saat robot didekatkan ke Objek 11 atau Objek 12. Untuk menghentikan simulasi dengan bersih, tekan `Ctrl + C` lalu jalankan `pkill -9 -f "gz|rviz|ros2"` bila masih ada proses tersisa.

---

## 📁 Struktur Repositori

```text
.
├── README.md                          # Dokumentasi utama proyek
├── start_robot.sh                     # Skrip cepat memulai misi robot (/mission/command)
├── assets/images/                     # Diagram arsitektur, peta arena, grafik performa & screenshot
├── docs/
│   ├── PANDUAN_SIMULASI.md            # Panduan instalasi, pengoperasian & perekaman layar
│   └── LAPORAN_PENGUJIAN.md           # Laporan percobaan & analisis teknis lengkap
├── firmware/
│   └── dt14_coast_guard_esp32/        # Firmware ESP32 (Motor L298N, IMU GY-25, 3 LED, UDP)
└── src/
    ├── coast_guard_sim/               # Paket simulasi Gazebo Harmonic, Vision, A* Navigator & Capture
    └── robot_dt14/                    # Paket URDF, mesh STL robot DT-14 & utilitas Digital Twin
```

---

<div align="center">
  <sub>Dokumentasi dibuat untuk mata kuliah <b>Arsitektur Sistem Robot Cerdas (RET502)</b> • Politeknik Negeri Batam</sub>
</div>
