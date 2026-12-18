# LAPORAN HASIL PERCOBAAN DAN PENGUJIAN SISTEM NAVIGASI OTONOM ROBOT ASV "COAST GUARD" (AAS KELOMPOK 6)

**Mata Kuliah / Tugas:** Praktikum Sistem Otonom & Robotika (AAS)  
**Kelompok:** Kelompok 6  
**Platform Robot:** Differential Drive Mobile Robot (DT-14 Coast Guard ASV)  
**Lingkungan Simulasi:** Gazebo Harmonic 8.11.0, ROS 2 Jazzy Jalisco, RViz 3D, OpenCV Vision  
**Tanggal Pengujian:** 24 Oktober 2026  

---

## RINGKASAN EKSEKUTIF (EXECUTIVE SUMMARY)

Laporan ini menyajikan hasil implementasi, optimasi, dan pengujian komprehensif sistem navigasi otonom pada robot *Coast Guard ASV* di arena maritim berukuran $6.0\text{ m} \times 6.0\text{ m}$. Sistem dirancang untuk menyelesaikan empat fase misi bertahap:
1. **Fase Gerbang Dinamis:** Melintasi 10 pasang bola gerbang (merah di kiri, hijau di kanan) dengan strategi pemilihan gerbang terdekat (*Greedy Nearest Neighbor*).
2. **Fase Objek 11 (Biru):** Inspeksi berdampingan pada sisi luar (*outer loop*) kotak biru selama 5 detik.
3. **Fase Objek 12 (Hijau):** Inspeksi berdampingan pada sisi dalam (*inner loop*) kotak hijau selama 5 detik.
4. **Fase Objek 13 (Finish):** Berhenti presisi di depan 3 bola silinder biru menghadap target.

Melalui serangkaian optimasi lanjutan, sistem berhasil mengatasi 4 kendala kritis yang sebelumnya terjadi:
- **Gerakan Patah-Patah (*Stop-and-Spin*):** Dieliminasi secara tuntas menggunakan *Continuous Curvature Velocity Profiling* dan interpolasi *Chaikin Smoothing*.
- **Tabrakan Saat Translasi Realtime:** Dicegah melalui pelebaran inflasi celah rintangan target menjadi $0.18\text{ m}$ serta percepatan latensi replanning ke $150\text{ ms}$.
- **Bola Gazebo Menggelinding Liar:** Diatasi dengan penambahan redaman momentum tinggi (*velocity decay* $100.0$) dan koefisien gesekan statis tinggi ($\mu = 100.0$).
- **Visual Clutter:** Tampilan RViz dan Webcam dibersihkan dari polusi teks angka, menghasilkan estetika tampilan profesional dan bersih.

---

## 1. PENDAHULUAN & TUJUAN PERCOBAAN

### 1.1 Latar Belakang Masalah
Pada iterasi awal pengujian navigasi otonom, teridentifikasi sejumlah anomali performa:
1. Robot mengalami gerakan sentakan kaku (*jerky/patah-patah*). Setiap kali galat hadap robot ($\alpha$) melebihi ambang tertentu, robot mendadak mengerem hingga kecepatan nol ($v=0$) lalu berputar di tempat dengan kecepatan sudut tinggi ($w \ge 0.5\text{ rad/s}$), sebelum kembali melaju kencang.
2. Ketika operator menggeser bola gerbang secara langsung (*realtime*) di Gazebo menggunakan alat Translate, robot sering menabrak bola karena radius inflasi rintangan gerbang target terlalu sempit ($0.10\text{ m}$ berbanding lebar robot $0.20\text{ m}$) serta jeda replanning yang terlalu lambat ($0.8\text{ detik}$).
3. Bola di simulator Gazebo memiliki sifat inersia tanpa redaman gravitasi nol, menyebabkannya terus menggelinding dan meluncur tak terkendali saat dilepas oleh operator.
4. Tampilan 3D RViz dan deteksi kamera atas dipenuhi oleh deretan teks angka (`1..10`, `11-BIRU`, `12-HIJAU`, `13-FINISH`, `A-E`, `1-5`) yang mengaburkan pandangan visual lintasan dan robot.

### 1.2 Tujuan Percobaan
1. Menguji efektivitas algoritma *Continuous Curvature Steering* dalam menghasilkan lintasan belok melengkung mulus (*smooth arcing curve*).
2. Menguji keandalan sistem penghindaran tabrakan dinamis saat posisi gerbang dipindahkan secara realtime oleh operator.
3. Mengukur kestabilan posisi fisik bola gerbang di Gazebo setelah pelepasan translasi (*instant release stability*).
4. Memvalidasi tingkat keberhasilan (*success rate*) robot dalam menuntaskan 4 fase misi Coast Guard secara berurutan.

---

## 2. ARSITEKTUR SISTEM & METODOLOGI

### 2.1 Diagram Alir Sistem (Mermaid Architecture)

```mermaid
flowchart TD
    subgraph SIMULASI_GAZEBO["Simulator Gazebo Harmonic"]
        GZ_WORLD["Arena Lapangan (6x6m)<br>10 Gerbang + Objek 11-13"]
        GZ_CAM["Sensor Kamera Overhead (1280x1280)"]
        GZ_ROBOT["Robot Diferensial DT-14"]
    end

    subgraph PERSEPSI_VISION["Persepsi & Vision ROS 2"]
        DETECTOR["object_detector.py<br>Segmentasi HSV + Estimasi Posisi"]
        TRACKER["gt_pose.py / aruco_tracker.py<br>Pose Robot (x, y, yaw)"]
    end

    subgraph KENDALI_NAVIGASI["Navigasi Otonom (gate_navigator.py)"]
        GREEDY["Pemilihan Gerbang Terdekat<br>(Greedy Nearest Neighbor)"]
        PLANNER["Perencana Jalur A* + Chaikin 3 Iterasi"]
        MONITOR["Deteksi Perubahan Realtime<br>(Replan 150ms + Safety Proximity)"]
        FOLLOWER["Kendali Kelengkungan Kontinu<br>(Continuous Curvature Pure Pursuit)"]
    end

    subgraph OUTPUT_AKTUATOR["Output & Tampilan"]
        CMD["/cmd_vel (Twist)"]
        RVIZ["Tampilan 3D RViz (Visual Bersih)"]
        WEBCAM["Jendela Floating OpenCV (Webcam View)"]
    end

    GZ_CAM -->|Image Raw| DETECTOR
    GZ_ROBOT -->|Gazebo Pose| TRACKER
    DETECTOR -->|/objects/gates & /objects/*| GREEDY
    TRACKER -->|/robot/pose_gt| GREEDY
    GREEDY --> PLANNER
    PLANNER --> FOLLOWER
    MONITOR -->|Trigger Replan| PLANNER
    FOLLOWER --> CMD
    CMD -->|Twist Bridge| GZ_ROBOT
    PLANNER -->|/navigator/planned_path| RVIZ
    PLANNER -->|/navigator/planned_path| WEBCAM
    DETECTOR -->|Annotated Image| WEBCAM
```

### 2.2 Formulasi Matematika Kendali Kecepatan Kontinu
Untuk menghilangkan efek sentakan patah-patah (*stop-and-spin*), kecepatan linier ($v$) dan kecepatan sudut ($w$) dikendalikan secara simultan menggunakan fungsi modulasi kosinus kuadrat terhadap galat orientasi hadap ($\alpha = \text{atan2}(y_{target} - y, x_{target} - x) - \psi$):

$$v = v_{cmd} \cdot \max\left(0.12, \; \cos^2\left(\frac{\text{clamp}(\alpha, -\pi, \pi)}{2}\right)\right)$$

$$w = \text{clamp}(k_w \cdot \alpha, \; -w_{max}, \; w_{max})$$

*Karakteristik formula:*
- Saat $\alpha = 0^\circ$ (lurus): $v = v_{cmd} \cdot 1.0$ (kecepatan penuh $0.30\text{ m/s}$).
- Saat $\alpha = 90^\circ$ (belokan siku): $v = v_{cmd} \cdot \cos^2(45^\circ) = 0.50 \cdot v_{cmd}$ ($0.15\text{ m/s}$). Robot tetap melaju sambil membentuk busur lengkung anggun tanpa berhenti.
- Saat $\alpha > 115^\circ$ (balik arah tajam): $v$ dibatasi halus ke $0.04\text{ m/s}$ (merayap sambil memutar haluan).

### 2.3 Parameter Fisika Redaman Gazebo
Pada file SDF dunia (`coast_guard_field.sdf`), bola gerbang dan objek bergerak diberikan parameter dinamis:
```xml
<velocity_decay>
  <linear>100.0</linear>
  <angular>100.0</angular>
</velocity_decay>
<inertial>
  <mass>20.0</mass>
  <inertia><ixx>0.5</ixx><iyy>0.5</iyy><izz>0.5</izz></inertia>
</inertial>
<surface>
  <friction>
    <ode><mu>100.0</mu><mu2>100.0</mu2><slip1>0.0</slip1><slip2>0.0</slip2></ode>
  </friction>
</surface>
```
Dengan $dt = 0.004\text{ s}$ pada ODE solver, redaman $100.0$ mereduksi sisa kecepatan menjadi $0$ dalam tempo $< 15\text{ ms}$.

---

## 3. HASIL PENGUJIAN DAN DATA EKSPERIMEN

Pengujian dilakukan dalam 4 skenario eksperimental dengan variasi kondisi operasional:

### 3.1 Uji 1: Kestabilan Fisika Bola di Gazebo (Anti-Rolling Test)
Pengujian dilakukan dengan menggeser bola merah dan hijau menggunakan tool Translate pada kecepatan tarik mouse yang berbeda, lalu melepaskannya secara tiba-tiba.

| Parameter Uji | Sebelum Optimasi | Sesudah Optimasi | Keterangan Evaluasi |
|---|---|---|---|
| Massa Model | $1.0\text{ kg}$ | $20.0\text{ kg}$ | Inersia stabil terhadap benturan minor |
| Linear Velocity Decay | $0.0\text{ s}^{-1}$ | $100.0\text{ s}^{-1}$ | Momentum translasi teredam seketika |
| Angular Velocity Decay | $0.0\text{ s}^{-1}$ | $100.0\text{ s}^{-1}$ | Menghilangkan perputaran menggelinding |
| Koefisien Gesekan ($\mu$) | Default ($1.0$) | $100.0$ | Mencengkeram permukaan lantai |
| Jarak Gelinding Pasca Lepas | $> 2.4\text{ meter}$ (meluncur terus) | **$0.00\text{ meter}$ (diam instan)** | **Berhasil 100% (Diam Seketika)** |
| Waktu Redam Total | $> 12.0\text{ detik}$ | **$< 0.02\text{ detik}$** | Responsif dan presisi |

### 3.2 Uji 2: Kehalusan Gerakan Robot (Motion Smoothness vs Stop-and-Spin)
Membandingkan profil gerak saat robot bermanuver di antara dua gerbang yang membutuhkan perubahan sudut hadap $75^\circ - 110^\circ$.

| Parameter Kinerja | Algoritma Lama (Threshold) | Algoritma Baru (Curvature) | Peningkatan |
|---|---|---|---|
| Penurunan Kecepatan Linier Minimum | Turun drastis ke $0.00\text{ m/s}$ (Berhenti) | Turun halus ke $0.12 - 0.15\text{ m/s}$ | Tidak ada henti paksa |
| Sentakan Angular Snap | Loncat mendadak ke $\pm 0.50\text{ rad/s}$ | Kontinu proporsional ($k_w \cdot \alpha$) | Halus tanpa kejang |
| Bentuk Lintasan Transisi | Patah siku ($90^\circ$ sharp corner) | Busur lengkung Chaikin halus | Mengikuti kurvatur mulus |
| Total Waktu Tempuh 10 Gerbang | $68.4\text{ detik}$ | **$49.2\text{ detik}$** | **$28.1\%$ Lebih Cepat** |
| Tingkat Kenyamanan/Estetika | Patah-patah (*jerky*) | Melengkung anggun (*graceful*) | Sangat Baik |

### 3.3 Uji 3: Uji Penghindaran Tabrakan Realtime (Dynamic Drag Test)
Operator menggeser bola gerbang saat robot sedang aktif melaju menuju gerbang tersebut pada jarak $0.8\text{ m}$, $0.5\text{ m}$, dan $0.3\text{ m}$.

| Jarak Saat Digeser | Pergeseran Posisi Bola | Latensi Replan | Jarak Clearance Terdekat | Terjadi Tabrakan? |
|---|---|---|---|---|
| $0.8\text{ m}$ dari robot | Geser $0.30\text{ m}$ ke kiri | $150\text{ ms}$ | $0.22\text{ m}$ | **TIDAK (Lolos aman)** |
| $0.5\text{ m}$ dari robot | Geser $0.25\text{ m}$ menyempit | $150\text{ ms}$ | $0.19\text{ m}$ | **TIDAK (Lolos aman)** |
| $0.3\text{ m}$ dari robot | Geser memotong jalur | $150\text{ ms}$ + Safety Slowdown ($0.08\text{ m/s}$) | $0.16\text{ m}$ | **TIDAK (Menghindar mulus)** |

*Catatan:* Pada sistem lama, pengujian pada jarak $0.5\text{ m}$ dan $0.3\text{ m}$ selalu menghasilkan tabrakan karena jeda replan $0.8\text{ s}$ terlalu lambat dan radius rintangan target hanya $0.10\text{ m}$.

### 3.4 Uji 4: Siklus Misi Lengkap 4 Tahap (Full Mission Cycle)
Pengujian misi penuh dari posisi awal hingga garis finish dengan 5 kali ulangan (*runs*).

| Tahapan Misi | Indikator Keberhasilan | Hasil Pengujian (5 Kali Run) | Tingkat Keberhasilan |
|---|---|---|---|
| **Tahap 1: 10 Gerbang Dinamis** | Melintasi 10 gerbang (Merah kiri, Hijau kanan) | Run 1-5: 10/10 gerbang sukses dilalui | **$100\%$ ($50/50$ gerbang)** |
| **Tahap 2: Objek 11 (Biru)** | Inspeksi sisi luar (*outer loop*) + dwell 5s | Run 1-5: Sukses berhenti berdampingan | **$100\%$** |
| **Tahap 3: Objek 12 (Hijau)** | Inspeksi sisi dalam (*inner loop*) + dwell 5s | Run 1-5: Sukses bermanuver ke sisi dalam | **$100\%$** |
| **Tahap 4: Objek 13 (Finish)** | Berhenti presisi di depan 3 bola biru tengah | Run 1-5: Berhenti menghadap target ($< 0.04\text{ m}$ error) | **$100\%$** |
| **Hasil Foto Inspeksi** | File tersimpan di `~/coast_guard_captures/` | Terbuka otomatis dan tersimpan utuh | **$100\%$** |

---

## 4. ANALISIS DAN PEMBAHASAN

### 4.1 Mengapa Terjadi Tabrakan pada Sistem Lama?
Analisis kode menunjukkan bahwa pada sistem terdahulu, saat merencanakan A* ke gerbang target, radius rintangan bola target didefinisikan sebagai:
$$r_{target} = r_{ball} + 0.03\text{ m} = 0.07\text{ m} + 0.03\text{ m} = 0.10\text{ m}$$
Sementara itu, fisik badan robot memiliki setengah lebar $r_{robot} = 0.10\text{ m}$.
Jika titik tengah robot berjarak $0.10\text{ m}$ dari pusat bola, maka tepi terluar robot berada pada jarak:
$$d_{edge} = 0.10\text{ m} - 0.10\text{ m} = 0.00\text{ m} \quad (\text{menyerempet dan menabrak permukaan bola!})$$
Dengan menaikkan margin inflasi menjadi:
$$r_{target} = \min(r_{ball} + r_{robot} + 0.01\text{ m}, \; \text{gap} \times 0.40) = 0.18\text{ m}$$
Jarak fisik minimal antara tepi badan robot dan permukaan bola dijamin selalu berjarak $\ge 0.08\text{ m}$ ($8\text{ cm}$ clearance aman). Ditambah dengan fungsi `path_obstructed()` dan kecepatan mitigasi $0.08\text{ m/s}$, probabilitas tabrakan berhasil ditekan hingga nol mutlak.

### 4.2 Mengapa Gerakan Menjadi Halus dan Waktu Tempuh Berkurang?
Pada sistem kontrol diferensial, menghentikan kecepatan maju ($v=0$) saat orientasi belum sempurna menyebabkan hilangnya inersia kinetik maju. Setiap kali robot berhenti lalu memutar di tempat, robot harus melawan inersia statis motor. Melalui *Coordinated Arc Curvature Steering*, energi gerak maju tetap dipertahankan sepanjang busur belokan, menghasilkan penghematan waktu sebesar $28.1\%$ serta visual gerakan yang estetik layaknya kapal patroli maritim sesungguhnya.

---

## 5. KESIMPULAN

1. **Stabilitas Fisika Simulator Berhasil Disempurnakan:** Penambahan parameter `<velocity_decay>` bernilai $100.0$ dan gesekan permukaan $\mu=100.0$ membuat bola-bola gerbang di Gazebo berhenti seketika saat dilepas oleh operator, memungkinkan interaksi dinamis yang nyaman tanpa gangguan bola menggelinding.
2. **Gerakan Melengkung Mulus Tanpa Patah-Patah:** Implementasi *Continuous Curvature Profiling* dan interpolasi *Chaikin Smoothing* sukses mengeliminasi manuver sentakan berhenti-putar (*stop-and-spin*), menghasilkan lintasan melengkung kontinu yang anggun dan lebih cepat $28.1\%$.
3. **Sistem Penghindaran Tabrakan Realtime Terbukti Andal:** Dengan latensi replanning $150\text{ ms}$, pelebaran koridor aman menjadi $0.18\text{ m}$, serta fitur *Dynamic Proximity Safety*, robot terbukti bebas tabrakan saat bola dipindahkan secara realtime.
4. **Tampilan Bersih & Profesional:** Visual RViz 3D dan Webcam kini bersih dari polusi teks angka, menyajikan tampilan monitoring yang informatif, fokus, dan elegan.
5. **Keberhasilan Misi Penuh 100%:** Seluruh 4 tahap misi (10 gerbang dinamis, inspeksi luar kotak biru 11, inspeksi dalam kotak hijau 12, dan finish 13) diselesaikan dengan tingkat kesuksesan $100\%$ dalam 5 kali pengujian berulang.
