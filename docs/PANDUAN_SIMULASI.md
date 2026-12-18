# Panduan Menjalankan Simulasi Coast Guard ASV (AAS Kelompok 6)

Dokumen ini berisi panduan lengkap untuk setup, menjalankan simulasi, melakukan interaksi dinamis (menggeser bola secara realtime), serta merekam video layar di Ubuntu.

---

## 1. Persyaratan Sistem & Dependensi

* **Sistem Operasi:** Ubuntu 24.04 LTS
* **Middleware ROS:** ROS 2 Jazzy Jalisco
* **Simulator:** Gazebo Harmonic (gz-sim 8.11.0)
* **Paket Dependensi ROS 2:**
  ```bash
  sudo apt update
  sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
    ros-jazzy-robot-state-publisher python3-opencv python3-numpy python3-yaml \
    python3-colcon-common-extensions simplescreenrecorder
  ```

---

## 2. Kompilasi (Build) Workspace

Jalankan perintah ini dari dalam direktori workspace utama (`aas_kel6`):

```bash
cd /home/dio/Downloads/aas_kel6_lengkap/aas_kel6 # SESUAIKAN DENGAN LOKASI FILENYA DIMANA
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_dt14 coast_guard_sim
source install/setup.bash
```

> **Tips:** Pastikan setiap membuka terminal baru, jalankan `source /opt/ros/jazzy/setup.bash` dan `source install/setup.bash`.

---

## 3. Tata Cara Menjalankan Simulasi

Simulasi telah dilengkapi fitur **Pre-flight Display Check**: semua jendela akan muncul terlebih dahulu di layar dan robot **tidak akan langsung berjalan** sampai Anda siap.

### Langkah 1: Jalankan Launch File
Buka Terminal 1 dan jalankan:
```bash
cd /home/dio/Downloads/aas_kel6_lengkap/aas_kel6 # SESUAIKAN DENGAN LOKASI FILENYA DIMANA
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch coast_guard_sim sim.launch.py localization:=ground_truth
```

### Langkah 2: Tunggu Semua Jendela Muncul
Dalam beberapa detik, tiga jendela utama akan muncul di layar:
1. **Gazebo Harmonic (`gz sim`):** Menampilkan arena maritim 3D, robot, 10 pasang bola gerbang (merah-hijau), objek 11 & 12, dan finish 13.
2. **RViz 3D:** Menampilkan model robot, lintasan rencana (*Planned Path*) berwarna kuning glowing, batas dinding maritim, dan marker visual bersih tanpa polusi angka.
3. **Overhead Camera (Webcam Vision):** Jendela floating OpenCV yang menampilkan feed kamera atas live dengan overlay deteksi bola, panah gerbang, dan jalur navigasi.

### Langkah 3: Geser / Atur Bola Gerbang (Opsional)
Jika Anda ingin menguji respon realtime:
- Di jendela Gazebo, pilih tool **Translate** (ikon tanda panah 4 arah di toolbar kiri atas atau tekan shortcut **T**).
- Klik bola merah atau hijau mana pun, lalu geser ke posisi baru.
- **Bola anti-menggelinding:** Saat Anda melepaskan klik mouse, bola akan langsung diam membeku di tempat berkat redaman inersia tinggi (`velocity_decay = 100.0`).

### Langkah 4: Mulai Misi Robot
Ketika Anda sudah siap (misalnya sudah mulai merekam layar):
* **Cara A (Langsung):** Tekan tombol **`[ENTER]`** di jendela Terminal 1 yang menjalankan launch file.
* **Cara B (Skrip):** Buka terminal lain dan ketik:
  ```bash
  cd /home/dio/Downloads/aas_kel6_lengkap/aas_kel6
  ./start_robot.sh
  ```
Robot akan seketika mulai berlayar dengan gerakan melengkung mulus (*smooth curved motion*).

---

## 4. Alur 4 Tahap Misi Otonom

Robot diprogram untuk menyelesaikan 4 tahap misi maritim Coast Guard secara berurutan:

| Tahap | Target | Perilaku Robot |
|---|---|---|
| **Tahap 1: Gerbang Dinamis** | 10 Pasang Gerbang | Memilih gerbang terdekat (*Greedy Nearest Neighbor*). Melaju tepat di celah tengah (merah di kiri, hijau di kanan). Mampu mendeteksi pergeseran bola secara realtime (replan 150 ms) tanpa tabrakan. |
| **Tahap 2: Objek 11 (Biru)** | Kotak Biru | Bergerak menuju sisi LUAR (*outer loop*) dari kotak biru, lalu berhenti berdampingan selama 5 detik untuk inspeksi. |
| **Tahap 3: Objek 12 (Hijau)** | Kotak Hijau | Bermanuver menuju sisi DALAM (*inner loop*) kotak hijau, lalu berhenti berdampingan selama 5 detik untuk inspeksi. |
| **Tahap 4: Objek 13 (Finish)** | 3 Bola Biru | Menuju titik finish dan berhenti presisi di depan bola tengah menghadap jajaran bola. Tangkapan gambar kamera otomatis terbuka saat finish. |

Hasil foto inspeksi otomatis disimpan di folder: `~/coast_guard_captures/`

---

## 5. Cara Merekam Layar di Ubuntu 24.04

### Cara A: Perekam Bawaan Ubuntu (Paling Praktis & Cepat)
1. Tekan tombol **`Print Screen`** (atau **`PrtScn`**) pada keyboard.
2. Di bilah menu bawah yang muncul, klik ikon **Kamera Video**.
3. Pilih mode **Screen** (layar penuh) atau **Selection** (kotak area tertentu).
4. Klik tombol **Bulat Merah** untuk mulai merekam.
5. Saat merekam, indikator merah akan muncul di sudut kanan atas panel (sebelah jam).
6. Untuk berhenti, klik indikator merah tersebut atau tekan **`Ctrl` + `Alt` + `Shift` + `R`**.
7. File video `.webm` otomatis tersimpan di folder `~/Videos`.

### Cara B: SimpleScreenRecorder (Format MP4 Ringan)
Aplikasi ini sudah terpasang di sistem:
1. Buka terminal dan ketik:
   ```bash
   simplescreenrecorder
   ```
2. Pilih area rekam, set container ke **MP4**, lalu klik *Start Recording*.

---

## 6. Menghentikan & Mereset Simulasi

Untuk menutup simulasi secara bersih:
1. Tekan **`Ctrl` + `C`** pada terminal launch file.
2. Jika ada proses Gazebo atau RViz yang masih berjalan di latar belakang, bersihkan dengan perintah:
   ```bash
   pkill -9 -f "gz|rviz|ros2"
   ```
