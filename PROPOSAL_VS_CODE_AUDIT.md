# Audit Kesesuaian Proposal PA vs. Implementasi Aktual (`src/`)

**Dokumen Proposal:** `buku ta/Progres_PA_Paulus Windi Kurniawan.docx` (*Pengendalian Gerak Berbasis Persepsi Visual dan Adaptive Admittance Control pada Cognitive Robotic Arm*)  
**Ground Truth Kode:** `/home/lvinz/living-lab/cra_ws/src/` (`actuator`, `cra`, `motion`, `msgs`, `perception`, `planning`, `simulation`, antarmuka `azure_kinect_ros_driver`)  
**Konteks Tambahan:** `CRA_PROJECT_STATUS.md`, `README.md`, `src/cra/config/*.yaml`  
**Fokus Arahan Pembimbing:** Penyelesaian menyeluruh untuk **1 lengan (5-DOF)** terlebih dahulu.

---

## Ringkasan Eksekutif

Implementasi aktual di `src/` saat ini **sangat matang pada sisi antisipasi non-kontak (Persepsi Visual Azure Kinect → Rekonstruksi 8-Kapsul Manusia → Planning C++ GNG + A\*/Dijkstra + RRT-Connect → Safety Guard & Multi-Joint Retreat → Trajectory Tracking di MuJoCo)** untuk **1 lengan 5-DOF**, bahkan jauh lebih lengkap daripada yang dituliskan di Bab 3 Proposal.  

Sebaliknya, **seluruh pilar kedua Proposal (Mitigasi Kontak Fisik: Estimasi Torsi Eksternal berbasis arus aktuator, *Interaction State Estimation*, dan *Adaptive Admittance Control*) belum terimplementasi di `src/`** (0 kecocokan di `actuator`, `motion`, `simulation`, dan `msgs`), sedangkan driver hardware `ServoComponent` baru hardcoded **2 motor** (`ID 0, 1`) dan mode `robot` di `MotionComponent` baru berupa uji ramp hardcoded di `RobotInitializer::PosRobotInit()`.

---

## 1. Matriks Perbandingan per Subsistem

| Subsistem | Proposal (`Progres_PA_Paulus Windi Kurniawan.docx`) | Implementasi Aktual (`src/`) | Status Kesesuaian |
| :--- | :--- | :--- | :--- |
| **1. Lingkup Sistem & Konfigurasi Robot** | • **Dual-arm** (2 lengan × 5-DOF = 10 joint `J1–J10`, Bab 3 *Mekanisme CRA*, Gambar 3.2).<br>• Simulasi di **Gazebo** (Bab 3 *Simulasi Robot pada Gazebo*, Gambar 3.3).<br>• Aktuator **Dynamixel H54-100-S500-R** (Bab 3 *Pengolahan Umpan Balik*) / **H54-200-S500-R** (Bab 3 *Keluaran Perintah Gerak*) & **H42-20-S300-R** via U2D2.<br>• Pengujian pada robot nyata (Tabel 2.1 baris 8). | • **Single-arm (1 lengan, 5-DOF)**: `joint1`–`joint5` di `src/cra/models/robot_model/cognitive_robotics_arm.xml` & `src/cra/config/robot.yaml`.<br>• Simulasi di **MuJoCo** (`src/simulation/simulation/robot_simulation.py`), bukan Gazebo.<br>• `src/actuator/servo/src/servo_component.cpp` hardcoded **2 motor** (`ID 0, 1`: `PH42`, `PH54`) di `/dev/ttyUSB1`.<br>• Mode aktif: `robot.mode: simulation` (`robot.yaml`). | **Berubah signifikan** (2→1 lengan, Gazebo→MuJoCo, hardware baru parsial 2 motor) |
| **2. Persepsi Visual & Human/Collision Checking (`perception`, `planning/collision`)** | • *Depth camera* mendeteksi manusia & proyeksi 3D $(X,Y,Z)$ via Pers. 2.6/3.2 lalu transformasi TF ke `base_link` (Pers. 3.3).<br>• Tidak membahas pengenalan identitas, klasifikasi objek detail, maupun prediksi gerak kompleks (Bab 1 *Batasan Masalah*).<br>• Evaluasi jarak minimum manusia–robot $d_{\min}$ (Pers. 3.15–3.16). | • **Terimplementasi penuh** memakai **Azure Kinect** (`k4a_ros_device.cpp`) → `SkeletonTransformNode` (24 joint tubuh atas, TF2 ke `base_link`) → `WorkspaceMonitorNode` (zona poligon biner `SAFE/WARNING/CRITICAL`) → `ReconstructionNode` (voxel `2 cm` → **8 kapsul tubuh atas** + EMA asimetris `alpha_up=0.4`, `alpha_down=0.2`) → `/vision/human/geometry` (`HumanCapsuleArray`).<br>• Collision checking `OBB_CAPSULE` di `src/planning/src/collision/` (`safety_margin: 0.05 m`, `planning_margin: 0.07 m`, `revision_deadband: 0.015 m`, freshness check).<br>• Belum ada prediksi gerak/kecepatan manusia (sesuai batasan). | **Sesuai & jauh lebih detail di kode** |
| **3. Motion Planning & Dynamic Replanning (`planning`, `motion`)** | • *Trajectory planner* berbasis interpolasi posisi end-effector $x_{\text{ref}}(t)$ (Pers. 2.1, 3.1) + koreksi trajectory berbasis visual.<br>• Pemetaan ruang kerja ke joint melalui *Forward Kinematics* (DH, Pers. 2.2–2.3, 3.5) dan *pseudo-inverse Jacobian* $\dot{q} = J^+ \dot{x}$ (Pers. 2.4–2.5, 3.6–3.7).<br>• Tidak menyebut GNG, A\*, Dijkstra, RRT-Connect, maupun *retreat*. | • Mode aktif `motion.control_mode: joint_trajectory` (`motion.yaml`); `CartesianController` tersedia tetapi tidak aktif.<br>• Planning C++ (`planning_node`, `src/planning/src/`): **GNG offline** (`50.000` sampel → `1.000` node) + **A\* & Dijkstra incremental** + **RRT-Connect** (`ext_ext`, `ext_con`, `con_con`, sesi persisten + pruning).<br>• Dynamic replanning: `humanGuard()` + `validateRetainedRoute()` → `STOP/RELEASE/EXECUTE` → replanning.<br>• **Multi-Joint Clearance-Gradient Retreat** (`findMarginRetreat()`) saat `HUMAN_TOO_CLOSE` & status `TARGET_BLOCKED_BY_HUMAN`. | **Berubah arsitektur & jauh lebih maju di kode** |
| **4. Actuator Feedback & Estimasi Torsi Eksternal (`actuator`, `msgs`)** | • Baca `Present Position`, `Present Velocity`, `Present Current` via U2D2 (Bab 3 *Pengolahan Umpan Balik Aktuator*).<br>• Konversi data mentah (Pers. 3.4) + filtering arus & kecepatan.<br>• Hitung deviasi arus $\Delta I_i = I_i - I_{\text{ref},i}$ (Pers. 3.8) dan estimasi torsi interaksi $\hat{\tau}_i = K_t \Delta I_i$ (Pers. 3.9).<br>• *Interaction State Estimation* membedakan: tanpa interaksi, tahanan berlawanan arah, dorongan searah gerak (Bab 3 & Skenario 3). | • `ServoComponent::ReadJointFeedback()` (`servo_component.cpp`) membaca `Present Current` (raw int16), `Present Velocity`, `Present Position` (10 Hz) untuk **2 motor saja** dan menerbitkan ke `/servo/joint_feedback` (`msgs/msg/JointFeedback`).<br>• Tidak ada filtering arus, kalibrasi arus acuan $I_{\text{ref}}$, estimasi torsi $\hat{\tau}_i$, maupun *Interaction State Estimation*.<br>• Di simulasi: `robot_simulation.py` tidak mengisi field `effort` pada `/joint_states`; `motion::JointFeedback` hanya membaca `name` dan `position`. | **Gap besar** (pembacaan raw parsial 2 motor; estimasi torsi & state interaksi belum ada) |
| **5. Adaptive Admittance Control & Mitigasi Kontak (`cra`, `motion`, `actuator`)** | • Penyesuaian masukan interaksi $\tau_{\text{adm},i} = \alpha(s_i)\hat{\tau}_i$ (Pers. 3.10).<br>• Model admittance joint-space $M_v \ddot{q}_{\text{adm}} + D_v \dot{q}_{\text{adm}} = \tau_{\text{adm}}$ (Pers. 2.7, 3.11) dengan parameter adaptif terhadap fase interaksi.<br>• Penggabungan perintah $\dot{q}_{\text{cmd}} = \dot{q}_{\text{ref}} + \dot{q}_{\text{adm}}$ (Pers. 3.12) + saturasi $\pm 0.30\text{ rad/s}$ (Pers. 3.13) → `Goal Velocity` ke Dynamixel. | • **Belum ada sama sekali** di `src/motion/`, `src/actuator/`, maupun `src/cra/config/`.<br>• `JointController::update()` hanya melakukan feedforward + proportional tracking (`v_ref + gain * e`).<br>• `MotionGuard::filterVelocity()` melakukan clamp kecepatan sesuai `motion.joint.speed` (`0.40 rad/s` di `motion.yaml`, bukan `0.30 rad/s`).<br>• Mode `robot` di `MotionComponent` hanya menjalankan `RobotInitializer::PosRobotInit()`. | **Belum terimplementasi** |
| **6. Integrasi Sistem, ROS Topics/Msgs & Skenario Pengujian (`msgs`, `cra`, `simulation`, `planning/test`)** | • 4 Skenario Uji (Tabel 3.1): (1) Estimasi posisi pergelangan tangan di 10 titik referensi (error rata-rata & std dev, Pers. 3.14); (2) Penyesuaian trajectory tanpa/statis/dinamis ($d_{\min}$ & waktu respons, Pers. 3.15–3.17); (3) Estimasi interaksi fisik pada arm kanan & kiri (akurasi klasifikasi, Pers. 3.18); (4) Perbandingan Admittance Tetap vs Adaptive Admittance (perpindahan end-effector & osilasi setelah interaksi). | • Launch terintegrasi penuh di `src/cra/launch/cra.launch.py` (MuJoCo + Motion + Planning + Vision + RViz + Target GUI + logging).<br>• `src/msgs/`: 5 `.msg` (`HumanCapsule`, `HumanCapsuleArray`, `JointFeedback`, `SetPosition`, `SetVelocity`) & 3 `.srv` (`GetJoint`, `SetOperatingMode`, `SetTorque`). Tidak ada msg/srv untuk torsi/kontak/admittance.<br>• Uji tersedia: `verify_native_runtime_simulation.py`, `test_hold_control.py`, log kasus nyata `logs/cases/`. Skrip uji Skenario 1, 3, dan 4 belum ada. | **Parsial** (integrasi visi–planning–motion solid; uji 1, 3, 4 belum ada) |

---

## 2. Yang Sudah Sama / Sesuai Proposal

1. **Pemanfaatan *Depth Camera* untuk Deteksi & Transformasi Koordinat Manusia ke `base_link`** (Bab 1 *Batasan*, Bab 3 *Persepsi Visual*, Pers. 3.2–3.3)
   - Bukti kode: `src/azure_kinect_ros_driver/src/k4a_ros_device.cpp`, `src/perception/vision/src/nodes/skeleton_transform_node.cpp`, `src/perception/vision/src/frame/frame_transformer.cpp`, `src/perception/vision/src/nodes/reconstruction_node.cpp`.
2. **Batasan Persepsi Tanpa Pengenalan Identitas & Tanpa Prediksi Aktivitas Kompleks** (Bab 1 *Batasan Masalah* poin 4, Bab 2 *Penelitian Terkait* Murugesan et al.)
   - Bukti kode: `src/perception/vision/src/` hanya memakai pengamatan pose tubuh saat ini (*current observation*), tanpa classifier identitas maupun prediksi berbasis *deep learning*.
3. **Target Posisi Sebagai Masukan Eksternal** (Bab 1 *Batasan Masalah* poin 2, Bab 3 *Target Gerak*)
   - Bukti kode: `src/simulation/simulation/target_gui.py` (`/simulation/set_target`) dan `src/simulation/simulation/robot_simulation.py` (`/simulation/target_marker` & `/motion/target_position`).
4. **Antisipasi Kontak Berbasis Jarak Minimum Manusia–Robot & Koreksi/Penghentian Gerak** (Bab 1 *Tujuan*, Bab 3 *Persepsi Visual untuk Penyesuaian Gerak*, Pers. 3.15–3.16)
   - Bukti kode: `src/planning/src/collision/human_geometry.cpp` (`robotHumanClearance`), `src/planning/src/planning_safety.cpp` (`humanGuard`, `validateRetainedRoute`).
5. **Keluaran Pengendali Berupa Perintah Kecepatan Joint (*Goal Velocity*) + Pembatasan Kecepatan (*Clamping*)** (Bab 1 *Batasan Masalah* poin 7, Bab 3 *Keluaran Perintah Gerak*, Pers. 3.13)
   - Bukti kode: `src/motion/src/motion_component/motion_component.cpp` (`/motion/joint_velocity_command`), `src/motion/src/modules/motion_guard.cpp` (`MotionGuard::filterVelocity`), `src/actuator/servo/src/servo_component.cpp` (`/servo/set_velocity`).
6. **Forward Kinematics, Jacobian, dan Trajectory Interpolation Tersedia di Subsistem Motion** (Bab 2 *Pengendalian Gerak*, Bab 3 *Kinematika Robot*, Pers. 2.1–2.5, 3.1, 3.5–3.7)
   - Bukti kode: `src/motion/src/kinematics/robot_kinematics.cpp`, `src/motion/src/kinematics/jacobian.cpp`, `src/motion/src/controllers/cartesian_controller.cpp`, `src/motion/src/trajectory/trajectory_generator.cpp`.
7. **Pembacaan Umpan Balik Internal Aktuator Dynamixel (`Present Current`, `Present Velocity`, `Present Position`) via U2D2** (Bab 3 *Pengolahan Umpan Balik Aktuator* — parsial 2 motor)
   - Bukti kode: `src/actuator/servo/src/servo_component.cpp` (`ServoComponent::ReadJointFeedback`), `src/msgs/msg/JointFeedback.msg`.

---

## 3. Yang Sudah Berbeda / Berubah dari Proposal

| Aspek | Tertulis di Proposal | Implementasi Aktual di `src/` | Dampak / Penjelasan |
| :--- | :--- | :--- | :--- |
| **Jumlah Lengan & DOF** | Dual-arm 10-DOF (`J1–J10`, Bab 3 *Mekanisme CRA*, Tabel 3.1 Skenario 3) | Single-arm 5-DOF (`joint1..joint5`, `cognitive_robotics_arm.xml`) | Selaras dengan arahan pembimbing untuk menyelesaikan 1 lengan terlebih dahulu; perlu disinkronkan di Bab 1, 2, dan 3. |
| **Platform Simulasi** | **Gazebo** (Bab 3 *Simulasi Robot pada Gazebo*) | **MuJoCo** (`robot_simulation.py` + `cognitive_robotics_arm.xml` + MuJoCo collision context di `planning`) | MuJoCo dipakai seragam baik untuk simulasi fisika maupun *collision checking* internal C++ di `planning`. |
| **Arsitektur Perencanaan & Kontrol Gerak** | Interpolasi trajectory Cartesian + koreksi visual + *pseudo-inverse Jacobian* (Bab 3) | *Joint-space motion planning* (**GNG + A\*/Dijkstra + RRT-Connect**) di `planning_node` → `JointController` (`motion.control_mode: joint_trajectory`) | Jauh lebih kuat untuk menghindari obstacle 3D kompleks dibanding koreksi Cartesian lokal, tetapi belum tercermin di Bab 2 & Bab 3. |
| **Model Representasi Manusia** | Titik koordinat skeleton / pergelangan tangan (Bab 3 *Persepsi Visual* & Skenario 1) | Rekonstruksi voxel `2 cm` → **8 kapsul 3D tubuh atas** + cek jarak **OBB–Capsule** (`human_capsule.cpp`, `human_geometry.cpp`) | Lebih aman karena mempertimbangkan volume seluruh tubuh atas dan seluruh link robot (`link1`–`link5`), bukan hanya titik pergelangan tangan. |
| **Batas Kecepatan Operasional** | $\pm 0.30\text{ rad/s}$ (Bab 3 *Keluaran Perintah Gerak*, Pers. 3.13) | `motion.joint.speed: 0.40` rad/s di `src/cra/config/motion.yaml` (dengan `joint.max_velocity = 0.6 * speed` di `motion_component.cpp:128`) | Nilai di `motion.yaml` dinaikkan untuk simulasi `RTF ~0.5x`; saat uji robot fisik perlu dievaluasi kembali terhadap batas aman `0.30 rad/s`. |
| **Inkonsistensi Tipe Motor di Proposal** | Bab 3 *Pengolahan Umpan Balik* menyebut **H54-100-S500-R**, sedangkan Bab 3 *Keluaran Perintah Gerak* & Daftar Pustaka [20] menyebut **H54-200-S500-R** | `servo_component.cpp` menggunakan `PH54` (komentar: `PH54-100-S500-R`) & `PH42` (`PH42-020-S300-R`) | Perlu diseragamkan di buku TA sesuai spesifikasi fisik motor yang benar-benar terpasang di lab. |
| **Typo & Duplikasi di Proposal** | Subbab `Pengujian Estimasi Kondisi Interaksi Fisik` tertulis **dua kali** (yang kedua seharusnya `Pengujian Respons Adaptive Admittance Control`), penomoran Persamaan 3.16–3.18 berulang, serta typo `gerakne4drya` | — | Perlu dibersihkan saat revisi buku TA. |

---

## 4. Gap Dua Arah

### A. Ada di Proposal, Belum Ada di `src/`

#### 1. Benar-benar Belum Dibuat (0% Implementasi)
- **Estimasi Torsi Eksternal berbasis Arus Aktuator** (Pers. 3.8–3.9: kalibrasi/model arus acuan $I_{\text{ref}}$, filtering arus, konversi $\hat{\tau}_i = K_t \Delta I_i$).
- **Interaction State Estimation** (klasifikasi kondisi: *tanpa interaksi*, *tahanan berlawanan arah gerak*, *dorongan searah gerak* menggunakan kombinasi $\Delta \hat{\tau}$, selisih posisi, dan arah kecepatan).
- **Adaptive Admittance Control** (Pers. 2.7, 3.10–3.11: model $M_v \ddot{q}_{\text{adm}} + D_v \dot{q}_{\text{adm}} = \tau_{\text{adm}}$, penyesuaian parameter adaptif, serta mode pembanding *Fixed Admittance Control* untuk Skenario 4).
- **Penggabungan Perintah Kecepatan Adaptif** (Pers. 3.12: $\dot{q}_{\text{cmd}} = \dot{q}_{\text{ref}} + \dot{q}_{\text{adm}}$ di dalam `MotionComponent` / `JointController`).
- **Simulasi Injeksi Kontak / Gaya Eksternal di MuJoCo** (aplikasi `qfrc_applied` / `xfrc_applied` untuk menguji Skenario 3 & 4 di simulasi sebelum ke robot fisik).
- **Antarmuka ROS untuk Interaksi & Admittance** (pesan/topik untuk `external_torque`, `interaction_state`, dan parameter admittance di `src/msgs/`).
- **Skrip Evaluasi Skenario 1, 3, dan 4** (uji akurasi 10 titik referensi kamera dengan error/std dev, uji akurasi klasifikasi interaksi fisik, uji perbandingan *Fixed* vs *Adaptive Admittance*).

#### 2. Baru Berupa Stub / Kerangka Parsial
- **Driver Aktuator 5-DOF (`src/actuator/servo/src/servo_component.cpp`)**: baru hardcoded 2 motor (`DXL_ID_COUNT = 2`, `ID 0, 1`) dan hanya mendukung mode `VELOCITY_MODE`/`POSITION_MODE`; belum dikonfigurasi untuk 5 joint penuh dan belum mengekspor arus terfilter/konversi torsi.
- **Mode Hardware pada `MotionComponent` (`src/motion/src/motion_component/motion_component.cpp` & `robot_initializer.cpp`)**: saat `robot.mode == "robot"`, loop utama hanya menjalankan tes ramp kecepatan 2 servo (`0 → +3 → 0 → -3 → 0 RPM`), belum terhubung ke `JointController`, `/motion/joint_path`, maupun umpan balik `/servo/joint_feedback`.
- **Feedback `velocity` & `effort` di Motion & Simulasi**: `robot_simulation.py` belum mengisi `effort` pada `/joint_states`, dan `src/motion/src/modules/joint_feedback.cpp` baru membaca `name` dan `position` (belum membaca `velocity` maupun `effort`).
- **Launch Hardware (`src/cra/launch/motion.launch.py` vs `tuning.launch.py`)**: `cra.launch.py` hanya memuat `MotionComponent` tanpa `ServoComponent`; kombinasi keduanya baru ada di `tuning.launch.py`.

### B. Sudah Ada di `src/`, Belum Tertulis di Proposal

Fitur-fitur berikut sudah berjalan nyata di `src/` dan memiliki nilai kontribusi teknis tinggi untuk dimasukkan ke Bab 2, Bab 3, dan Bab 4 buku TA:

1. **Arsitektur Native C++ Multi-Node Terpisah** (`planning_node` C++ + `motion_component` C++ + `vision` C++ + `robot_simulation.py` + `debug_node.py` RViz display-only) dengan pemisahan ketat antara *execution* dan *visualization*.
2. **Pemetaan Workspace Offline Berbasis *Growing Neural Gas (GNG)*** (`src/planning/planning/offline/generate_workspace.py`, `gng_workspace.py`, `joint_graph.py`: `50.000` sampel FK 5-DOF → `1.000` node GNG + multi-posture joint graph).
3. **Hierarchical Hybrid Motion Planner (`A* → Dijkstra → RRT-Connect`)** (`src/planning/src/graph/`, `src/planning/src/rrt/`):
   - Pencarian graf *incremental* (`slice_budget_ms: 10 ms`) agar tidak memblokir callback ROS.
   - Eskalasi otomatis berbasis budget (`6 s` A\* → `6 s` Dijkstra → `6 s` RRT-Connect, seluruhnya `< data_timeout 10 s`).
   - **3 varian Bidirectional RRT** (`ext_ext`, `ext_con`, `con_con`), *backward-first sampling*, sesi persisten dengan *pruning* saat lingkungan berubah (`RrtSessionStore`), dan mode visualisasi `playback` di RViz.
4. **Rekonstruksi Geometri Manusia 8-Kapsul + *OBB–Capsule Collision Checking*** (`src/perception/vision/src/human/human_capsule.cpp`, `src/planning/src/collision/human_geometry.cpp`):
   - Pemodelan 8 segmen tubuh atas dengan radius adaptif dari voxel `2 cm` dan EMA asimetris (`alpha_up=0.4`, `alpha_down=0.2`).
   - Pemisahan margin: **`safety_margin: 0.05 m`** (batas keras `STOP`) vs **`planning_margin: 0.07 m`** (buffer anti-jitter saat search) + **`revision_deadband: 0.015 m`** (meredam jitter Kinect tanpa mengorbankan ketepatan cek keselamatan *real-time*).
5. **Mekanisme *Multi-Joint Clearance-Gradient Retreat*** (`src/planning/src/path/recovery_paths.cpp::findMarginRetreat`, `src/planning/src/planning_safety.cpp::prepareMarginRetreat/guardMarginRetreat`):
   - Mengeluarkan robot secara aman dari zona `HUMAN_TOO_CLOSE` (`0 < d < 5 cm`) menggunakan gabungan arah gradien 5 joint dengan syarat *monotonic* dan *non-worsening* seluruh pasangan link–kapsul.
6. **Target Guard GUI & Status `TARGET_BLOCKED_BY_HUMAN`** (`src/simulation/simulation/target_gui.py`, `src/planning/src/graph/route_coordinator.cpp`, `src/planning/planning/visualization/debug_node.py`):
   - Overlay proyeksi kapsul manusia di Target GUI yang memblokir input target `< 6 cm` dari badan, serta pembedaan status `TARGET_BLOCKED_BY_HUMAN` (menunggu manusia bergeser) dari `GOAL_UNREACHABLE`.
7. **Protokol Keselamatan Handshake & Execution Guard** (`STOP`/`RELEASE`/`EXECUTE` antara Planning & Motion, *freshness check* kamera `HUMAN_VISION_UNKNOWN` + latch `human_observed_since_empty`, `OrderedSegmentProgress`, dan `ExecutionMonitor` untuk `TRACKING_ERROR`/`STALLED`/`GOAL_TIMEOUT`).

---

## 5. Rekomendasi Action Plan (Fokus 1 Lengan 5-DOF Terlebih Dahulu)

### A. Revisi Buku Proposal / TA

| Prioritas | Bagian Buku | Tindakan Konkret |
| :---: | :--- | :--- |
| **P1** | **Bab 1 (Batasan) & Bab 3 (Mekanisme CRA, Kinematika, Skenario Uji)** | Ubah lingkup secara eksplisit dari **dual-arm (10-DOF, J1–J10)** menjadi **single-arm 5-DOF (`joint1`–`joint5`)**; sesuaikan skenario pengujian pada Tabel 3.1 agar fokus pada 1 lengan. |
| **P1** | **Bab 3 (Simulasi Robot)** | Ganti subbab *Simulasi Robot pada Gazebo* menjadi **Simulasi Robot pada MuJoCo** (sesuai `cognitive_robotics_arm.xml` dan `robot_simulation.py`), serta jelaskan pemanfaatan MuJoCo untuk fisika dan *collision checking*. |
| **P1** | **Bab 2 & Bab 3 (Perencanaan Gerak & Persepsi Visual)** | Tambahkan teori & desain yang sudah nyata berjalan di `src/`: **GNG workspace graph**, **A\* & Dijkstra incremental**, **RRT-Connect (`ext_ext`/`ext_con`/`con_con`)**, **rekonstruksi 8-kapsul & OBB–Capsule (`5 cm`/`7 cm` margin, deadband `1.5 cm`)**, serta **Multi-Joint Retreat**. |
| **P2** | **Bab 3 (Aktuator & Parameter)** | Seragamkan tipe motor (pastikan H54-100-S500-R atau H54-200-S500-R), sinkronkan penjelasan batas kecepatan simulasi (`0.40 rad/s`) vs operasional fisik (`0.30 rad/s`), dan dokumentasikan `Target Guard` serta status `TARGET_BLOCKED_BY_HUMAN`. |
| **P3** | **Editorial Bab 3** | Perbaiki judul subbab duplikat `Pengujian Estimasi Kondisi Interaksi Fisik` (yang kedua → `Pengujian Respons Adaptive Admittance Control`), rapikan nomor Persamaan 3.16–3.18 yang berulang, dan perbaiki typo (`gerakne4drya`). |

### B. Pekerjaan Kode di `src/` (Agar Siklus Visual → Planning → Admittance Utuh pada 1 Lengan)

| Prioritas | Package & File Target | Pekerjaan Teknis |
| :---: | :--- | :--- |
| **P1** | `src/simulation/simulation/robot_simulation.py`, `src/motion/src/modules/joint_feedback.cpp` | Lengkapi umpan balik dinamika di simulasi: publikasikan `effort` (torsi aktuator + gaya eksternal terinjeksi) pada `/joint_states`, baca `velocity` & `effort` di `motion::JointFeedback`, dan tambah topik uji injeksi torsi/gaya eksternal (`qfrc_applied` / `xfrc_applied`) di MuJoCo untuk simulasi kontak fisik. |
| **P1** | `src/motion/` (modul baru: `interaction_estimator`, `admittance_controller`) & `src/cra/config/motion.yaml` | Implementasikan **Estimasi Torsi Eksternal** ($\hat{\tau}_i$ dari selisih effort/arus + low-pass filter), **Interaction State Estimation** (`NONE` / `RESISTIVE` / `ASSISTIVE` berbasis $\hat{\tau}_i$, error posisi, & arah kecepatan), dan **Adaptive Admittance Control** (mode `fixed` vs `adaptive`, Pers. 3.10–3.12) yang terintegrasi dengan `JointController` + `MotionGuard` (tetap tunduk pada `STOP` dari `planning_node`). |
| **P1** | `src/msgs/` | Tambahkan pesan ringan (misal `InteractionState.msg` atau topik telemetry di `motion`) untuk merekam `estimated_torque`, `interaction_state`, parameter admittance ($M_v, D_v$), dan `admittance_velocity` guna keperluan analisis Bab 4. |
| **P2** | `src/actuator/servo/src/servo_component.cpp` & `src/motion/src/motion_component/motion_component.cpp` | Perluas `ServoComponent` dari 2 motor menjadi **5 motor** (ID & tipe dibaca dari konfigurasi, bukan hardcoded) dan hubungkan `robot_mode: robot` pada `MotionComponent` agar menjalankan `JointController` + `AdmittanceController` menggunakan `/servo/joint_feedback` (menggantikan tes ramp di `RobotInitializer`). |
| **P2** | `src/cra/config/planning.yaml` | Kembalikan `planner_mode: combined` dan `astar.algorithm: combined` setelah selesai pengambilan video eksperimen RRT murni agar alur penuh `A* → Dijkstra → RRT` aktif saat integrasi. |
| **P3** | `src/cra/launch/` | Rapikan `motion.launch.py` / `cra.launch.py` agar otomatis memuat `ServoComponent` ketika `robot.mode == "robot"`, serta daftarkan tes integrasi ke `colcon test`. |

### C. Skenario Uji & Pengambilan Data (Menjawab 4 Rumusan Masalah Proposal)

| Prioritas | Skenario & Rumusan Masalah | Eksperimen & Metrik yang Wajib Diambil |
| :---: | :--- | :--- |
| **P1** | **Skenario 2 (RM 2 — Penyesuaian Gerak Berbasis Visual)** | Jalankan di simulasi MuJoCo + Azure Kinect pada 3 kondisi (tanpa hambatan, manusia statis, manusia dinamis melintasi lintasan) untuk mode `combined` (`A* → Dijkstra → RRT`). Rekam: **$d_{\min}$ manusia–robot** (verifikasi $\ge 0.05\text{ m}$), **waktu respons `STOP`/replan**, **rasio sukses *Multi-Joint Retreat***, dan perbandingan **A\* vs Dijkstra vs 3 varian RRT (`ext_ext`, `ext_con`, `con_con`)** (waktu pencarian, jumlah node, tingkat keberhasilan). |
| **P1** | **Skenario 3 & 4 (RM 3 & RM 4 — Estimasi Interaksi & Adaptive Admittance)** | Setelah modul admittance selesai (Bagian B-P1), uji di MuJoCo (lalu robot fisik bila siap) pada 3 kondisi: *tanpa interaksi*, *tahanan berlawanan arah*, dan *dorongan searah*. Bandingkan **Fixed Admittance vs Adaptive Admittance**. Rekam: **perubahan $\hat{\tau}_i$**, **akurasi klasifikasi interaksi (Pers. 3.18)**, **perpindahan end-effector (Pers. 3.16)**, **perubahan parameter $D_v/M_v$**, dan **indeks osilasi/stabilitas pasca-interaksi (Pers. 3.17–3.18)**. |
| **P2** | **Skenario 1 (RM 1 — Estimasi Posisi Manusia)** | Buat skrip logging sederhana dari `/vision/skeleton/base_frame` pada **10 titik referensi statis** terukur terhadap `base_link` (dengan kalibrasi TF `base_link -> camera_base` aktual). Hitung **rata-rata penyimpangan posisi 3D (mm, Pers. 3.14)** dan **standar deviasi** di tiap titik. |
| **P3** | **Validasi Robot Fisik (1 Lengan 5-DOF)** | Setelah integrasi `ServoComponent` 5-DOF selesai (Bagian B-P2), ulangi Skenario 2, 3, dan 4 pada lengan fisik dengan batas kecepatan konservatif (`0.30 rad/s`) untuk melengkapi kolom *"pengujian pada robot nyata"* (Tabel 2.1 Proposal). |
