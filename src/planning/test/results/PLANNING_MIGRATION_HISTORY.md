# Historical Planning migration notes

This is the architecture document before the full native-runtime source switch.
Paths and successful checks below refer to the revisions recorded at that time.
They do not establish that the current C++ runtime builds or behaves identically.
See ../../ARCHITECTURE.md for the current source layout and verification status.

# Arsitektur Planning CRA

**Status pada 12 Desember 2026.** Package memakai `ament_cmake` dan
`ament_cmake_python`. Executable `planning_node` masih menjalankan node ROS
Python. Node menggunakan modul terkompilasi `cra_planning_native` untuk
operasi di tabel migrasi. Struktur tujuan di bawah masih mencakup pekerjaan
yang belum diimplementasikan.

**Pembaruan source terbaru, belum dibangun atau diuji.** Pencarian RRT produksi,
termasuk seleksi clearance, memakai thread C++. Pemilihan goal, fallback IK,
pencarian graf melalui node perantara, dan recovery menggunakan konteks MuJoCo
milik C++. Node ROS masih Python. Urutan siklus manager dan polling fallback sudah
berada di C++, sementara layanan human guard, pemilihan request, dan adapter
transport masih memakai Python. Baca bagian
[kelanjutan migrasi runtime](#kelanjutan-migrasi-runtime--12-desember-2026)
untuk batas perubahan dan pekerjaan yang belum selesai. Catatan verifikasi
pada bagian terdahulu berlaku pada revisi saat dicatat, bukan perubahan terbaru.

## Kode yang berjalan sekarang

| Saat ingin memahami | Mulai dari |
| --- | --- |
| Input ROS, timer, dan pengiriman perintah | [`planning_node.py`](planning/planning_node.py), terutama `planning_cycle()` |
| STOP, recovery, dan keputusan lintasan | [`planning_cycle.cpp`](src/planning_cycle.cpp) untuk urutan siklus dan dispatch, [`planning_manager.cpp`](src/planning_manager.cpp) untuk state, serta adapter [`planning_manager.py`](planning/planning_manager.py) untuk layanan yang belum dipindah |
| Pilihan A*, Dijkstra, dan RRT | [`planner_modes.cpp`](src/planner_modes.cpp) serta [`robot.yaml`](../cra/config/robot.yaml) |
| Goal dan snapshot pencarian | [`goal_search.cpp`](src/path/goal_search.cpp), adapter [`goal_selection.py`](planning/goal_selection.py), dan [`astar_execution.py`](planning/astar_execution.py) |
| Algoritma graf | [`a_star.cpp`](src/graph/a_star.cpp) dan [`dijkstra.cpp`](src/graph/dijkstra.cpp) menentukan prioritas dalam traversal bersama. Binding ada di [`roadmap_bindings.cpp`](src/python/roadmap_bindings.cpp) |
| Collision dan persiapan lintasan | [`human_geometry.cpp`](src/collision/human_geometry.cpp), [`collision_filter.py`](planning/algorithms/collision_filter.py), dan [`path_validation.cpp`](src/path/path_validation.cpp) melalui [`PathPlanner`](planning/path_planner.py) atau worker RRT |
| Pohon, kelanjutan sesi, dan worker RRT | [`rrt_connect.cpp`](src/rrt/rrt_connect.cpp), [`rrt_session.cpp`](src/rrt/rrt_session.cpp), [`rrt_worker.cpp`](src/rrt/rrt_worker.cpp), serta adapter koordinator [`rrt_shadow.py`](planning/rrt_shadow.py) |
| Tampilan dan replay | [`visualization/`](planning/visualization/) dan [`rrt_replay.py`](planning/diagnostics/rrt_replay.py) |

## Struktur tujuan

Gunakan satu package ROS 2 bernama `planning`. CMake membangun runtime C++,
dan `ament_cmake_python` memasang modul visualisasi dan alat Python.
`planning_debug` menjadi executable Python dalam package yang sama. Konfigurasi
eksperimen tetap di [`src/cra/config/robot.yaml`](../cra/config/robot.yaml) dan
launch utama tetap dikelola oleh [package CRA](../cra/launch/planning.launch.py).

```text
src/planning/
├── AGENTS.md
├── ARCHITECTURE.md
├── CMakeLists.txt
├── package.xml
├── data/
│   ├── raw_workspace.npz
│   ├── workspace_graph.npz
│   └── workspace_graph_before.npz
├── launch/
│   ├── planning_debug.launch.py
│   ├── generate_workspace.launch.py
│   ├── generate_gng.launch.py
│   ├── visualize_workspace.launch.py
│   └── test_collision_filter.launch.py
├── include/planning/                         # Header .hh yang dipakai antarmodul
│   ├── joint_state.hh                        # JointState dan JointPath
│   ├── planning_manager.hh
│   ├── planning_cycle.hh
│   ├── graph/                                # Contoh a_star.hh, dijkstra.hh
│   ├── rrt/                                  # Contoh rrt_connect.hh, rrt_session.hh
│   ├── collision/
│   ├── python/                            # Adapter kompatibilitas selama migrasi
│   │   ├── collision_payload.cpp
│   │   ├── goal_bindings.cpp
│   │   ├── roadmap_bindings.cpp
│   │   └── rrt_worker_bindings.cpp
│   └── path/
├── src/                                      # Runtime C++
│   ├── planning_node.cpp
│   ├── planning_manager.cpp
│   ├── planning_cycle.cpp
│   ├── planner_modes.cpp
│   ├── path_planner.cpp
│   ├── graph/
│   │   ├── joint_graph.cpp
│   │   ├── a_star.cpp
│   │   ├── dijkstra.cpp
│   │   ├── roadmap_search.cpp
│   │   ├── roadmap_collision.cpp
│   │   └── graph_search.cpp
│   ├── rrt/
│   │   ├── rrt_connect.cpp
│   │   ├── rrt_session.cpp
│   │   ├── rrt_fallback.cpp
│   │   ├── rrt_coordinator.cpp
│   │   ├── rrt_trace.cpp
│   │   └── clearance_preference.cpp
│   ├── collision/
│   │   ├── human_geometry.cpp
│   │   ├── collision_filter.cpp
│   │   ├── collision_context.cpp
│   │   ├── collision_recovery.cpp
│   │   ├── obstacle_scene.cpp
│   │   └── human_capsule_monitor.cpp
│   └── path/
│       ├── goal_selection.cpp
│       ├── path_validation.cpp
│       ├── recovery_paths.cpp
│       └── execution_progress.cpp
├── planning/                                 # Modul Python
│   ├── visualization/
│   │   ├── debug_node.py
│   │   ├── planning_visualizer.py
│   │   ├── rrt_display.py
│   │   ├── rrt_animation.py
│   │   └── workspace_graph_mask.py
│   ├── diagnostics/
│   │   ├── rrt_replay.py
│   │   ├── gng_astar_debug.py
│   │   └── record_rrt_experiment.py
│   └── offline/
│       ├── generate_workspace.py
│       ├── gng_workspace.py
│       ├── joint_graph.py
│       ├── visualize_workspace.py
│       └── path_planner_demo.py
├── scripts/
│   └── planning_debug
└── test/                                     # Tes C++, tes Python, dan probe ROS
    ├── fixtures/
    └── results/
```

`PlanningManager` memiliki state permintaan, lintasan, dan handshake Motion.
Algoritma menerima konfigurasi awal, konfigurasi tujuan, dan konteks collision.
Hasil pencarian membawa lintasan atau alasan gagal. Visualisasi Python membaca
status dan ringkasan pohon pada frekuensi terbatas. Node debug dapat dijalankan
terpisah dari runtime meskipun keduanya terpasang dalam package yang sama.

## Dari target ke Motion

```mermaid
flowchart LR
    Input["Target, joint state, obstacle, geometri manusia"] --> Node["PlanningNode"]
    Node --> Manager["PlanningManager"]
    Manager --> Goal["Pemilihan goal"]
    Goal --> Search["A*, Dijkstra, atau RRT-Connect"]
    Search -->|Kandidat lintasan| Validate["Validasi saat penyerahan dan sebelum eksekusi"]
    Validate -->|Lintasan diterima| Manager
    Manager -->|STOP, RELEASE, EXECUTE| Motion["Motion"]
    Search -->|Ringkasan pohon| Debug["Debug Python dan RViz"]
```

- **Pencarian gagal.** Periksa `planner_modes.cpp`, `GraphSearch.retry_reason()`,
  lalu `PlanningManager._handle_graph_plan_failure()`. Pada mode gabungan,
  `NO_GRAPH_PATH` yang sah dapat langsung meminta RRT. Habisnya jatah A* dapat
  memindahkan pencarian ke Dijkstra sesuai konfigurasi. Snapshot yang
  kedaluwarsa memerlukan penanganan tersendiri.
- **RRT tersambung dan robot masih diam.** Periksa `_poll_rrt_fallback()`
  untuk penerimaan hasil, lalu `_dispatch_ready_path()` untuk validasi akhir
  dan status RELEASE. Jika `TRAJECTORY_SENT` sudah muncul, periksa
  `/motion/execution_status` dan `/motion/failure_reason`.
- **Robot bergerak dan marker belum terlihat.** Mulai dari
  [`rrt_display.py`](planning/visualization/rrt_display.py) dan opsi visualisasi
  RRT dalam YAML.

## Urutan implementasi dan verifikasi

| Tahap | Pekerjaan | Verifikasi |
| --- | --- | --- |
| **1. Baseline dan validasi lintasan** | Rekam hasil dua kasus di bawah. Ekstrak isi `prepare_execution_path()` dan `is_path_valid_steps()` ke `path_validation.py`. Pertahankan metode `PathPlanner` sebagai jalur akses. Worker RRT memakai fungsi yang sama dengan konteks collision eksplisit, menggantikan konstruksi `PathPlanner` melalui `object.__new__`. | Tes graph execution, RRT fallback, dan perubahan obstacle saat handoff. Review hasil sebelum tahap berikutnya. |
| **2. Struktur Python** | Kelompokkan collision, RRT, dan diagnostik. Pisahkan pencarian kandidat recovery dari keputusan gerak. Perbarui import, entry point, dan jalur di probe yang terkait. | Build package, tes import dari instalasi, serta ulangi dua kasus baseline. |
| **3. Geometri C++** | Mulai dari `segment_box_distances()`. Kirim data per batch melalui binding selama runtime Python masih aktif. | Bandingkan jarak dan keputusan collision, terutama di batas margin, saat segmen menyentuh kotak, dan pada input invalid. Ukur waktu termasuk overhead binding. |
| **4. Pencarian C++** | Port traversal A*/Dijkstra, kemudian RRT-Connect dan kelanjutan sesinya. Pertahankan jeda pencarian incremental, revisi scene, batas waktu, dan validasi kandidat. | Bandingkan status, fallback, lintasan valid, dan pembatalan saat input berubah menggunakan fixture dan seed yang tercatat. |
| **5. Runtime C++** | Pindahkan node dan manager setelah kesetaraan algoritma teruji. Pasang debug Python melalui `ament_cmake_python`. Pertahankan nama executable `planning_node`, topik, QoS, dan konfigurasi operator. | Uji build dari instalasi serta rantai Planning → Motion → MuJoCo. Verifikasi STOP dan RELEASE saat data manusia berubah atau hilang. |

Pada tahap implementasi, pertahankan konfigurasi eksperimen, aturan fallback,
margin, dan umur data yang sedang dipakai. RRT tetap mengikuti batas mode
simulasi yang berlaku saat ini. Uji dengan kamera dan manusia bergerak
dicatat sebagai verifikasi tersendiri.

### Review Tahap 1 — 11 Desember 2026

Sebelumnya, worker membuat `PathPlanner` melalui `object.__new__` agar bisa
memanggil metode persiapan lintasan. Kini worker memakai fungsi persiapan
dan validasi langsung dengan collision checker milik snapshot pekerjaannya.
Pemanggil `PathPlanner` tetap menggunakan metode semula, termasuk iterator
yang memberi kesempatan ke timer ROS sebelum pemeriksaan waypoint dan edge.

| Pemeriksaan pada checkout kerja | Sebelum ekstraksi | Sesudah ekstraksi |
| --- | --- | --- |
| Build package Planning | Lulus | Lulus |
| Unit test Planning (6 modul) | 253 lulus | 253 lulus |
| MuJoCo headless, graf terhubung | `GNG_ASTAR` → `COMPLETED` | `GNG_ASTAR` → `COMPLETED` |
| MuJoCo headless, graf terputus | `NO_GRAPH_PATH` → `FALLBACK_VALIDATED` → `RRT_CONNECT` → `COMPLETED` | Urutan yang sama |

Modul unit test yang dijalankan adalah `test_planner_modes`,
`test_astar_execution`, `test_astar_responsiveness`, `test_rrt_fallback`,
`test_dynamic_replanning`, dan `test_goal_selection`. Pembandingan langsung
terhadap validator lama juga menghasilkan keluaran yang sama pada sembilan
kasus: titik duplikat dengan interpolasi, bentuk input keliru, NaN, lintasan
diam, batas jumlah waypoint terlampaui, data manusia kedaluwarsa, kegagalan
waypoint, kegagalan edge, dan perubahan revisi selama iterator dijeda.

Keempat run headless menghasilkan lintasan pertama 3 waypoint sepanjang
0,9 rad. Motion mencapai `COMPLETED` pada gerakan pertama dan `STOPPED`
ketika pesan manusia sintetis menjadi invalid pada gerakan kedua. Probe
memastikan tidak ada EXECUTE atau RELEASE berikutnya setelah kehilangan input.
Laporan `connected.json`, `disconnected.json`, dan `unit.log` saat pengujian
tersimpan di container `cra-humble`, dalam direktori sementara
`/tmp/cra-stage1-before.i4Ebhz` dan `/tmp/cra-stage1-after.UyKc4u`.
Pengujian dengan Kinect dan manusia bergerak masih terbuka.

### Baseline yang dapat diulang

| Fixture | Hasil yang diperiksa |
| --- | --- |
| **Graf terhubung** | Rute `GNG_ASTAR` dieksekusi dan Motion melaporkan `COMPLETED`. |
| **Graf terputus** | `NO_GRAPH_PATH` memicu RRT. Lintasan RRT tervalidasi sebelum dikirim dan Motion melaporkan `COMPLETED`. |

Gunakan skrip [probe MuJoCo headless](test/verify_rrt_fallback_simulation.py)
dalam shell yang sudah memuat ROS 2 Humble dan hasil build workspace.
Probe memakai pesan geometri manusia sintetis dan domain ROS terisolasi 228.
Pastikan domain itu kosong sebelum menjalankan. Simpan hasil dengan nama
unik untuk perbandingan sebelum dan sesudah.

```bash
report_dir=$(mktemp -d /tmp/cra-planning-baseline.XXXXXX)
export ROS_DOMAIN_ID=228 ROS_LOCALHOST_ONLY=1

python3 src/planning/test/verify_rrt_fallback_simulation.py \
  --planner-mode combined --astar-mode incremental --connected-graph \
  --output "$report_dir/connected.json"

python3 src/planning/test/verify_rrt_fallback_simulation.py \
  --planner-mode combined --astar-mode incremental \
  --output "$report_dir/disconnected.json"
```

Untuk build dan tes terfokus setelah dependensi ROS tersedia:

```bash
colcon build --packages-select planning --symlink-install
PYTHONPATH="$PWD/src/planning:$PWD/src/planning/test${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest -q test_planner_modes test_astar_execution test_rrt_fallback
```

Gunakan [panduan mode planner](test/PLANNER_MODES.md) untuk membaca hasil.
Laporan terdahulu tersedia untuk [graf terhubung](test/results/planner_mode_combined_20261124.json)
dan [graf terputus](test/results/planner_mode_combined_gap_20261124.json).
Pengukuran lama menjadi referensi. Catat hasil baseline dari checkout yang
sedang dikerjakan sebelum membandingkan perubahan.

## Gaya kode

- Ikuti gaya C++ package Motion. Gunakan indentasi empat spasi, nama class
  seperti `RRTConnectPlanner`, method seperti `extendTree()`, dan variabel
  seperti `step_size_rad`. Simpan aturan format C++ di `.clang-format` saat
  kode C++ mulai ditambahkan. Gunakan `snake_case` untuk fungsi Python.
- Gunakan `.hh` untuk kontrak antarmodul dan `.cpp` untuk implementasi.
  Letakkan fungsi pembantu yang hanya dipakai satu file di implementasinya.
- Tulis fungsi utama dalam urutan yang bisa diikuti dari atas ke bawah.
  Pisahkan operasi ketika tanggung jawab dan masukannya jelas.
- Tulis komentar kode dalam bahasa Inggris. Jelaskan satuan, alasan aturan,
  kepemilikan state, atau kapan hasil boleh dipakai. Contoh `// Recheck the
  edge when the scene revision changes.`
- Gunakan nama status yang selaras di kode, tes, dan log. Catat perubahan
  status serta ringkasan percobaan. Batasi data RViz per interval.
- Ukur biaya pencarian dan jumlah collision check pada fixture yang sama
  sebelum menilai dampak porting atau optimasi.

### Membaca modul pencarian dan collision

- `include/planning/joint_state.hh` mendefinisikan urutan dan satuan tipe
  joint yang dipakai bersama oleh graf, collision, RRT, dan lintasan.
- `RoadmapSearch::advance()` menjalankan satu langkah per panggilan.
  Urutannya membaca antrean, menilai satu tetangga, lalu memeriksa edge
  jika mode pencarian memerlukannya pada tahap tersebut. Buka
  `joint_graph.cpp` untuk aturan konektor dan `roadmap_search.cpp` untuk
  cara pencarian menelusuri konektor itu.
- `collision_filter.cpp` memakai pembagian segmen yang sama untuk edge
  dan recovery. Edge biasa memeriksa kedua ujung. Recovery memakai kondisi
  awal yang sudah dibaca, lalu membandingkan clearance pada tiap sampel
  berikutnya. `human_capsule_monitor.cpp` mengurus batas umur yang berasal
  dari timestamp kamera dan waktu penerimaan.

Build refaktor ini lulus 422 tes Planning. Pada probe MuJoCo headless,
`GNG_ASTAR`, `GNG_DIJKSTRA`, dan fallback `RRT_CONNECT` masing-masing
mencapai `COMPLETED`, lalu `STOPPED` ketika input manusia sintetis menjadi
invalid saat gerakan berikutnya. Bukti pengujian tersimpan di
`/tmp/cra-planning-readability-HOx0In/` dalam container.

### Menjelaskan eksperimen A* dan Dijkstra

1. `JointGraph` menyimpan node dan edge GNG. `RoadmapQuery` menempatkan
   konfigurasi start dan goal pada dua indeks sementara di luar indeks
   graf. Keduanya terhubung ke node terdekat yang memenuhi batas perubahan
   per joint. Konektor adalah kandidat dan tetap perlu diperiksa.
2. `RoadmapSearch` mengambil node dari antrean, memperbarui biaya dan parent,
   lalu merangkai lintasan saat mencapai goal. Dijkstra memakai biaya
   yang ditempuh. A* menambahkan estimasi jarak joint menuju goal. Keduanya
   memakai traversal C++ yang sama.
3. C++ menyimpan hasil pemeriksaan node dan edge per revisi scene dan
   menentukan urutan validasi waypoint lalu edge untuk lintasan optimistis.
   Adapter Python masih menjadwalkan putaran pencarian dan memasok callback
   collision. Ketika pencarian pertama tidak memberi lintasan valid, graf
   sementara dapat menambahkan konektor lokal dari node yang telah dicapai.

Untuk membandingkan metode, jalankan A* dan Dijkstra pada target, konfigurasi
awal, graf, dan snapshot obstacle yang sama. Bandingkan status akhir, jumlah
state yang diekspansi, jumlah pemeriksaan collision, dan waktu pencarian.
Jika waktu habis sebelum pencarian selesai, status tersebut menunjukkan
batas percobaan. Kesimpulan tentang konektivitas graf memerlukan hasil
`NO_GRAPH_PATH` pada snapshot yang tetap valid sampai pencarian selesai.

Build setelah migrasi konektor lulus 422 tes. Pada fixture graf terhubung,
A* dan Dijkstra sama-sama menghasilkan tiga waypoint sepanjang 0,9 rad.
Pada fixture graf terputus, RRT menghasilkan lintasan tervalidasi.
Motion mencapai `COMPLETED` di ketiga skenario dan kemudian `STOPPED`
ketika input manusia sintetis menjadi invalid saat gerakan berikutnya.
Laporan tersimpan di `/tmp/cra-graph-query-2fHIEB/` dalam container.

## Catatan untuk melanjutkan

### Peta implementasi C++ yang sudah dipanggil runtime

Semua path berikut relatif terhadap package Planning. Deklarasi masing-masing
modul berada di `include/planning/` dengan subdirektori yang sama dan ekstensi
`.hh`. `src/python_bindings.cpp` menghubungkan pemanggil Python ke library
`planning_core`.

| Pemanggil | Implementasi C++ | Tanggung jawab yang sudah dipindahkan |
| --- | --- | --- |
| `planning/algorithms/collision_filter.py` | `src/collision/collision_filter.cpp` | Identifikasi joint dan geometri robot, inisialisasi margin, `mj_forward`, pembacaan kontak, sampling edge dan transisi recovery |
| `planning/algorithms/collision_filter.py`, `planning/astar_execution.py` | `src/collision/obstacle_scene.cpp` | Validasi dan pembaruan pose dan ukuran obstacle, pengaktifan mask collision, serta penyalinan obstacle ke scene graf dan snapshot worker RRT |
| `planning/path_planner.py` | `src/path/recovery_paths.cpp` | Pencarian retreat kontak statis dan retreat dari margin manusia. Lintasan kandidat diperiksa sebelum kembali ke manager |
| `planning/algorithms/collision_filter.py` | `src/collision/human_geometry.cpp`, `src/python/human_collision_bindings.cpp` | Pembentukan OBB dari MuJoCo, transformasi pose, jarak OBB–kapsul, serta laporan collision |
| `planning/planning_node.py`, `planning/algorithms/collision_filter.py` | `src/collision/human_capsule_monitor.cpp`, `src/python/human_collision_bindings.cpp` | Pembacaan pesan kapsul, kepemilikan observasi, validitas geometri, urutan timestamp, sisa umur snapshot, serta pengurutan kapsul sebelum membandingkan revisi |
| `planning/path_planner.py`, `planning/algorithms/collision_filter.py` | `src/path/path_validation.cpp`, `src/python/path_validation_bindings.cpp` | Interpolasi, batas jumlah waypoint dan pemeriksaan bertahap seluruh waypoint lalu edge pada revisi scene yang sama |
| `planning/goal_selection.py` | `src/path/goal_selection.cpp` | Urutan sampel dalam jendela target, pemeringkatan berdasarkan clearance, pemilihan seed, forward kinematics dan Jacobian dalam frame CRA, serta iterasi damped least-squares IK dengan batas joint |
| `src/python/roadmap_bindings.cpp` | `src/graph/{a_star,dijkstra,roadmap_search}.cpp` | Prioritas, antrean, biaya, parent dan traversal incremental. Checker scene masih dipanggil melalui callback Python |
| `planning/planning_node.py`, `planning/planning_manager.py`, `planning/path_planner.py` | `src/planner_modes.cpp` | Validasi dan pemilihan mode planner, tujuan fallback, alasan timeout, dan pilihan anggaran waktu |
| `src/python/roadmap_bindings.cpp` | `src/graph/{joint_graph,graph_search}.cpp` | Validasi biaya edge, adjacency tetap, dan graf sementara untuk satu permintaan. C++ menambah konektor start/goal, edge langsung yang memenuhi batas joint, serta konektor lokal bila diperlukan |
| `planning/algorithms/rrt_connect.py` | `src/rrt/{rrt_connect,rrt_session}.cpp` | Dua pohon, pencarian tetangga aktif, giliran ekspansi, CONNECT berulang, pelacakan parent, pemeriksaan ulang rantai ke akar, penonaktifan subtree, penyambungan lintasan, pemilihan backward sample dan state sesi |
| `planning/algorithms/rrt_connect.py` | `src/rrt/rrt_connect.cpp` | Urutan pemeriksaan revisi, data manusia, dan deadline, serta sertifikasi konfigurasi dan edge pada hasil RRT sekali jalan |
| `planning/algorithms/rrt_connect.py`, `planning/offline/path_planner_demo.py` | `src/path/path_validation.cpp` | Perhitungan panjang lintasan joint dalam radian |
| `planning/algorithms/clearance_preference.py` | `src/rrt/clearance_preference.cpp` | Sampling sepanjang lintasan, penilaian clearance minimum dan panjang lintasan, serta pemilihan kandidat berdasarkan batas panjang |
| `planning/planning_manager.py` | `src/planning_manager.cpp` | Pemeriksaan konteks untuk melanjutkan pencarian graf dan memulai RRT, termasuk status Motion, kepemilikan STOP, dan kesegaran input |
| `planning/astar_execution.py` | `src/graph/graph_search.cpp` | Klasifikasi alasan retry saat snapshot kedaluwarsa, data manusia tidak tersedia, atau scene berubah |
| `planning/planning_manager.py` | `src/path/execution_progress.cpp` | Proyeksi feedback, konfirmasi perpindahan segmen, dan pengukuran diagnostik waypoint serta segmen terdekat |

### Verifikasi runtime campuran

| Skenario | Baseline checkout Python | Runtime campuran Python dan C++ |
| --- | --- | --- |
| Regresi Planning pada tujuh modul | 256 lulus | 256 lulus |
| MuJoCo headless gabungan, graf terhubung | `GNG_ASTAR`, Motion `COMPLETED` | Sama |
| MuJoCo headless gabungan, graf terputus | `RRT_CONNECT`, Motion `COMPLETED` | Sama |
| Hilangnya validitas input manusia setelah gerakan baru dimulai | Motion `STOPPED` pada kedua fixture | Sama |
| Perbandingan jarak segmen–OBB | Fungsi Python pada HEAD | Selisih maksimum 8,33e-17 m pada 4.096 pasangan dengan seed 20261211. Uji satu nilai float di bawah, tepat pada, dan di atas 0,05 m memberi keputusan identik |
| Biaya satu batch 128 pasangan segmen–OBB | 155,2 µs | 75,1 µs. Median tujuh putaran, masing-masing 50 panggilan, pada container yang sama |

Fixture headless membuat node ROS di dalam proses uji. Kehadiran sumber
lintasan dan status Motion membuktikan integrasi pada fixture tersebut.
Waktu geometri hanya mengukur fungsi jarak. Pengujian ini memakai data
manusia sintetis. RViz interaktif dan Kinect fisik belum diuji.

Build terbaru lewat `colcon build --packages-select planning --symlink-install`
berhasil. `ros2 launch cra planning.launch.py` pada domain khusus mendaftarkan
`/planning_node` melalui entry point Python terpasang. Uji launch tersebut
menjalankan Planning sendiri. Probe MuJoCo di atas menguji gerakan.
Bukti JSON baseline berada di `/tmp/cra-migration-FsHzbX/`. Bukti terbaru
berada di `/tmp/cra-native-scene-final-dwItpx/` dalam container uji.

Suite lengkap setelah perubahan lulus 422 tes dengan `ulimit -Sn 8192`
pada shell pengujian. Percobaan discovery dengan soft limit bawaan 1024
kehabisan file descriptor. Perbandingan sebelum–sesudah tersedia untuk
subset 256 tes. Kasus Dijkstra langsung dan transisi pada deadline diuji
di `test_astar_execution.py`.

Pada pemeriksaan geometri MuJoCo, 260 konfigurasi diuji termasuk kedua batas
joint, nilai di luar batas, dan NaN. Sebanyak 258 konfigurasi diterima dan
menghasilkan posisi geometri serta urutan kontak yang identik dengan
pemanggilan MuJoCo dari Python. Dua input invalid ditolak.

Pengujian MuJoCo tambahan memakai data manusia sintetis. Pada ketiga
skenario di bawah, Motion mencapai `COMPLETED` pada lintasan pertama dan
`STOPPED` ketika input manusia dibuat invalid pada lintasan berikutnya.

| Skenario | Pemanggilan probe | Hasil |
| --- | --- | --- |
| Dijkstra langsung pada graf terhubung | `--planner-mode gng --connected-graph --graph-algorithm dijkstra --astar-mode incremental` | `DIJKSTRA_SEARCHING` dan `GNG_DIJKSTRA` |
| Handoff RRT dengan kapsul bergerak | `--planner-mode rrt --astar-mode incremental --changing-human` | Kandidat `RRT_CONNECT` lolos validasi dari revisi 24 ke 28 |
| Goal di luar sampel graf | `--planner-mode combined --astar-mode incremental --goal-gap` | Sumber goal `IK` dan lintasan `RRT_CONNECT` |

Percobaan awal mode gabungan dengan kapsul bergerak menerima lintasan RRT.
Probe gagal karena pemicunya `DIJKSTRA_BUDGET_EXHAUSTED` dan fixture
mengharapkan `NO_GRAPH_PATH`. Uji mode RRT langsung mengisolasi validasi
lintas revisi dari pemicu fallback graf.

### Model dan obstacle MuJoCo

`collision_filter.cpp` membaca metadata lima joint dan geometri benturan
di bawah `base_link`. `obstacle_scene.cpp` memvalidasi pose dan dimensi
sebelum mengubah ukuran, pose mocap, atau mask collision. Adapter Python
memperbarui revisi scene dan mengosongkan cache setelah perubahan berhasil.

Pencarian graf memakai model dan data MuJoCo terpisah. C++ menyalin ukuran,
mask, dan pose obstacle saat snapshot graf diambil. Adapter menyalin
timestamp kapsul yang asli agar pembuatan snapshot tidak memperpanjang masa
berlakunya. Snapshot obstacle RRT adalah objek C++ yang memiliki salinan
pose mocap, ukuran geometri, dan mask collision. Worker memulihkannya di C++
setelah memeriksa seluruh panjang array. Python masih mengatur antrean dan
serialisasi lintas proses menggunakan pickle.

Build lulus 422 tes Planning dan satu tes tambahan untuk memastikan pose
yang invalid tidak mengubah ukuran, mask atau revisi obstacle. Ketiga
probe MuJoCo headless mencapai `COMPLETED` lalu `STOPPED` setelah input
manusia sintetis menjadi invalid. Pada probe handoff dengan kapsul bergerak,
RRT lolos validasi dari revisi 24 ke 28. Laporan ada di
`/tmp/cra-obstacle-native-mC3Za2/` dalam container.

### Kelanjutan sesi RRT

`RrtSession` menyimpan kedua pohon, giliran pencarian, koneksi terakhir,
dan kebutuhan pemeriksaan ulang. Saat validasi menolak kandidat, sesi
membuang sertifikat scene dan mempertahankan cabang yang masih dapat
diperiksa. Akar dan jalur menuju koneksi lama diperiksa sebelum pencarian
dilanjutkan. `rrt_connect.cpp` juga memilih probe awal berdasarkan
perpindahan end-effector menjauhi goal.

`rrt_connect.py` masih menghubungkan sesi ke checker dan trace, menjaga
deadline, serta memasok sampel acak NumPy. Dengan demikian seed lama tetap
memakai generator yang sama. Worker RRT tetap menjalankan validasi handoff
pada scene terbaru sebelum manager menerima lintasan.

Build lulus 423 tes, termasuk kelanjutan sesi, sertifikasi ulang setelah
revisi scene berubah, dan pemilihan cabang saudara setelah subtree diblokir.
Ketiga probe MuJoCo headless mencapai `COMPLETED` kemudian `STOPPED`
setelah input manusia sintetis menjadi invalid. Pada probe RRT dengan
kapsul bergerak, handoff tervalidasi dari revisi 25 ke 28. Laporan ada di
`/tmp/cra-rrt-session-cpp-akP53w/` dalam container.

### Cache collision pada pencarian graf

`roadmap_collision.cpp` memisahkan hasil collision pada node dan edge
tetap dari hasil konektor start/goal sementara. Konektor diperiksa ulang
untuk setiap target atau posisi awal baru. Semua hasil pada graf tetap
dibuang bila revisi scene berubah. Pemeriksaan yang selesai setelah
data manusia kedaluwarsa tidak disimpan ke cache. A* dan Dijkstra memakai
aturan yang sama.

`path_validation.cpp` menjalankan satu pemeriksaan waypoint atau edge
per langkah saat menguji lintasan optimistis. Python masih menentukan
kapan pencarian dijeda dan kapan perlu percobaan ulang, serta memegang
collision checker. Fungsi pembanding sphere/mesh ditempatkan di
`test/human_collision_reference.py`.

Build lulus 423 tes. Tes graf mencakup perubahan revisi, kedaluwarsa
data manusia saat pemeriksaan edge, dan konfigurasi start baru pada revisi
yang sama. Ketiga probe MuJoCo mencapai `COMPLETED` dan `STOPPED` setelah
input manusia sintetis menjadi invalid. Laporan ada di
`/tmp/cra-roadmap-cache-EU21Rh/` dalam container.

Build snapshot RRT lulus 423 tes Planning. Lima tes worker mencakup
serialisasi lintas proses dan penolakan ukuran snapshot yang tidak cocok
sebelum mutasi scene. Fallback dan skenario kapsul bergerak keduanya
mencapai `COMPLETED` kemudian `STOPPED` setelah input manusia sintetis
dibuat invalid. Kandidat RRT pada skenario bergerak lolos validasi dari
revisi 25 ke 29. Laporan ada di `/tmp/cra-native-rrt-snapshot-FHEC12/`
dalam container.

### Pemeriksaan worker dan handoff RRT

`rrt_fallback.cpp` menghitung umur scene dan memeriksa apakah worker boleh
memulai atau mengembalikan hasil. Slice yang dijeda bisa dilanjutkan
selama masih berada dalam batas waktu permintaan asal. Handoff memakai
posisi awal dari feedback, membagi segmen sesuai batas perubahan joint,
lalu menjalankan callback collision terhadap snapshot terbaru. Python
masih menjadwalkan proses, menjalankan callback checker, dan menyusun
hasil serta trace untuk manager dan RViz.

Build lulus 424 tes. Tes worker memeriksa prioritas status saat data manusia
kedaluwarsa dan batas waktu permintaan habis, serta validasi handoff pada
scene terbaru. Kedua probe RRT MuJoCo mencapai `COMPLETED` lalu `STOPPED`
setelah input manusia sintetis dibuat invalid. Pada probe kapsul bergerak,
handoff lolos validasi dari revisi 25 ke 29. Laporan ada di
`/tmp/cra-rrt-worker-gate-7sxbqp/` dalam container.

### Pemeriksaan kandidat sebelum diterima manager

Koordinator memeriksa jumlah waypoint dan endpoint dari hasil pencarian
sebelum mengirim kandidat ke worker validasi. Manager memeriksa ulang
endpoint, batas joint, panjang segmen, dan perpindahan posisi awal robot
sebelum menerima hasil. Pemeriksaan numerik tersebut memakai fungsi C++
di `rrt_fallback.cpp`. Alasan penolakan dicatat di `rrt_handoff_validation`.
Anggaran kerja untuk pencarian dan validasi dibatasi oleh waktu yang
diminta, sisa deadline sesi, dan sisa umur snapshot.

Build lulus 425 tes. Tes manager membedakan bentuk, nilai non-finite,
ketidaksesuaian start atau goal, batas joint, dan segmen terlalu besar.
Fallback RRT dan probe kapsul bergerak mencapai `COMPLETED` lalu
`STOPPED` setelah input manusia sintetis dibuat invalid. Pada probe kapsul
bergerak, handoff lolos validasi dari revisi 26 ke 28. Laporan ada di
`/tmp/cra-rrt-result-validation-9EKcAA/` dalam container.

### Konteks penerimaan hasil RRT

`rrt_fallback.cpp` menetapkan alasan penolakan untuk pekerjaan yang masih
berjalan, kandidat yang baru diterima, dan lintasan setelah validasi ulang.
Ketiga fase memiliki urutan pemeriksaan sendiri. Contohnya, kandidat dengan
sertifikat yang kedaluwarsa ditolak sebelum memeriksa kondisi Motion.
Validasi ulang memeriksa kesegaran input dan revisi scene sebelum menerima
lintasan. Jika Motion berstatus `STOPPED`, penerimaan kandidat juga
mensyaratkan STOP dimiliki Planning. Python masih membaca state manager,
menjalankan callback pemeriksaan, dan mengirim perintah ke Motion.

Build lulus 426 tes. Tes tambahan memeriksa urutan alasan penolakan
dan memastikan pemeriksaan berikutnya tidak dijalankan ketika kandidat
sudah gugur. Kedua probe MuJoCo RRT mencapai `COMPLETED` lalu `STOPPED`
saat input manusia sintetis dibuat invalid. Handoff dengan kapsul bergerak
lolos validasi dari revisi 24 ke 28. Laporan tersimpan di
`/tmp/cra-rrt-context-CGDx0U/` dalam container.

### Keputusan retry RRT dan pengiriman lintasan

`rrt_fallback.cpp` memilih apakah sesi perlu memperbaiki cabang,
memvalidasi kandidat yang sama pada scene terbaru, atau kembali ke
replanning. Kandidat hanya dipakai ulang selama konteks dan deadline
permintaan masih berlaku. Worker juga memakai aturan C++ untuk memilih
antara melanjutkan slice, menyerahkan lintasan, dan menolak hasil.

`planning_manager.cpp` menentukan status tunggu, kapan gerak aktif perlu
dihentikan, serta pilihan RELEASE atau EXECUTE setelah validasi.
`planning_manager.py` masih memegang state ROS dan menjalankan collision
check. Manager menunggu konfirmasi RELEASE dan memvalidasi kembali
lintasan sebelum mengirim EXECUTE pada siklus berikutnya.

Retry RRT lulus 427 tes, dan build sesudah migrasi keputusan dispatch
lulus 428 tes. Tes mencakup feedback kedaluwarsa, STOP milik pihak lain,
dan konfirmasi RELEASE. Probe A*, fallback RRT, serta RRT dengan kapsul
bergerak mencapai `COMPLETED` kemudian `STOPPED` saat input manusia
sintetis dibuat invalid. Handoff pada probe kapsul bergerak tervalidasi
dari revisi 25 ke 28. Laporan ada di
`/tmp/cra-native-dispatch-qXMhDl/` dalam container.

### Balasan Motion dan batas waktu perintah

`planning_manager.cpp` mengklasifikasikan balasan Motion berdasarkan
status dan perintah yang sedang ditunggu. `STOPPED` saat Planning sedang
menunggu STOP adalah konfirmasi. `STOPPED` di luar permintaan itu membuat
manager membatalkan rute. `IDLE` mengonfirmasi RELEASE hanya ketika
RELEASE sedang ditunggu. Balasan `COMPLETED` dipakai saat eksekusi masih
aktif atau perintah EXECUTE belum dikonfirmasi.

C++ juga menentukan apakah fault dapat masuk recovery dan apakah waktu
tunggu balasan perintah habis. Perintah yang tercatat pending tanpa
timestamp diperlakukan sebagai timeout. Adapter Python masih menerapkan
perubahan state, mengosongkan feedback yang diterima sebelum STOP, dan
menerbitkan perintah melalui ROS.

Build lulus 429 tes. Tes acknowledgement mencakup STOP eksternal, batas
timeout, dan IDLE yang hanya mengonfirmasi RELEASE saat perintah itu
sedang ditunggu. A*, fallback RRT, dan RRT dengan kapsul bergerak
mencapai `COMPLETED` lalu `STOPPED` saat input manusia sintetis dibuat
invalid. Pada probe kapsul bergerak, handoff lolos dari revisi 24 ke 28.
Laporan uji ada di `/tmp/cra-native-motion-ack-5xOxy9/` dalam container.

### Bagian yang masih menjalankan Python

`planning_node.py` memegang transport ROS dan publikasi visualisasi.
`planning_manager.py` memiliki state target, permintaan recovery, dan pengiriman
STOP/RELEASE/EXECUTE. Beberapa aturan pemilihan perintah sudah di C++.
Orkestrasi seleksi goal, kepemilikan model MuJoCo, cache laporan collision,
RNG, serialisasi snapshot lintas proses, worker, dan
penjadwalan slice RRT masih memakai Python. Binding meminjam model dan data
MuJoCo dari checker, termasuk saat job graf atau RRT memakai salinan scene.
Build memakai SDK MuJoCo 3.1.6 dalam package Python, sesuai versi package Motion.

| Pemanggil saat ini | Logika yang dipindah | Implementasi C++ |
| --- | --- | --- |
| `planning_manager.py` | Progres beberapa waypoint dari satu pasangan sampel joint feedback, dengan urutan lintasan dan toleransi yang sama. | `src/path/execution_progress.cpp` |
| `astar_execution.py` | Batas waktu dan jumlah operasi per slice, serta pencatatan alasan pencarian dijeda. Generator Python masih memasok satu langkah pencarian. | `src/graph/graph_search.cpp` |
| `algorithms/collision_filter.py` | Membentuk batas lokal tiap link, membaca pose MuJoCo setelah forward kinematics, dan memeriksa jarak OBB–kapsul dalam satu panggilan. Binding menyusun laporan dan mempertahankan kunci per pasangan. | `src/collision/human_geometry.cpp`, `src/python/human_collision_bindings.cpp` |

CMake memilih `Release` jika tipe build belum diatur. Gunakan
`--cmake-args -DCMAKE_BUILD_TYPE=Debug` saat perlu menelusuri kernel C++.

### Verifikasi progres waypoint, slice graf, dan jarak OBB

| Pemeriksaan | Sebelum perubahan | Build Release setelah perubahan |
| --- | --- | --- |
| Suite Planning | 429 lulus | 429 lulus. Cakupan termasuk pergantian A* ke Dijkstra saat anggaran A* habis. |
| Graf terhubung di MuJoCo headless | `GNG_ASTAR`, Motion `COMPLETED` | Hasil sama. |
| Graf terputus di MuJoCo headless | `NO_GRAPH_PATH` → `RRT_CONNECT`, Motion `COMPLETED` | Hasil sama. |
| Kapsul sintetis bergerak saat handoff RRT | Lintasan lolos revalidasi, Motion `COMPLETED` | Lintasan lolos revalidasi dari revisi 25 ke 29, Motion `COMPLETED`. |
| Dijkstra di MuJoCo headless | `GNG_DIJKSTRA`, Motion `COMPLETED` pada build sebelumnya | `GNG_DIJKSTRA`, Motion `COMPLETED` saat simulasi dimulai tanpa data kamera. |

Pada keempat probe MuJoCo, Motion mencapai `STOPPED` saat input manusia yang
sudah valid dibuat invalid pada gerakan berikutnya. Dalam 1.000 scene OBB
sintetis, laporan kedua implementasi cocok sampai toleransi numerik
`1e-12 m`, termasuk di sekitar margin dan untuk jarak per pasangan.
Di build Release yang sama, waktu 1.000 panggilan tanpa laporan semua
pasangan turun dari 0,147 s pada adapter lama ke 0,023 s pada adapter baru.
Pengukuran itu mencakup binding dan pembuatan laporan. Latensi Planning
keseluruhan belum diukur. Laporan disimpan di
`/tmp/cra-native-release-su3wxw/` dalam container.

Uji `ros2 launch cra planning.launch.py` dari instalasi memuat 1.000 node
dan 4.453 edge dari graf workspace. Node masuk `WAITING_FOR_FEEDBACK` dan
berhenti normal saat launch ditutup. Entry point yang terpasang masih Python.
Probe headless memeriksa state Motion dan data marker secara programatis.
Tampilan RViz, Kinect, dan robot fisik belum diuji.

### Transformasi OBB langsung dari MuJoCo

`geometryLocalBox()` membuat OBB dari geometri kompilasi MuJoCo.
`robotHumanClearance()` membaca pose setelah forward kinematics, mengubah
pose kotak dari koordinat dunia ke base robot, lalu memeriksa semua kapsul
dalam frame yang sama. Adapter Python mempertahankan cache, pemeriksaan
umur data, pemeriksaan revisi, dan bentuk laporan yang diterima Planning.

Pada model CRA, 1.000 pose acak dengan delapan kapsul sintetis menghasilkan
status yang sama dan jarak yang cocok dalam `1e-12 m`. Saat beberapa kotak
berimpit dengan kapsul yang sama, pembulatan dapat memilih nama link
diagnostik berbeda. Semua jarak per pasangan cocok dalam toleransi tersebut.
Waktu 1.000 query tanpa rincian pasangan turun dari 47,7 ms ke 14,5 ms pada
build Release. Pengukuran mencakup binding dan laporan serta melewati cache.
Pengukuran dilakukan setelah forward kinematics sehingga durasi tersebut
mencakup query geometri saja.

Suite Planning lulus 430 tes, naik dari 429 pada baseline karena tambahan
tes base yang ditranslasi dan diputar. Empat probe MuJoCo headless
mencapai `COMPLETED` melalui A*, Dijkstra, fallback RRT dari `NO_GRAPH_PATH`,
dan RRT dengan perubahan revisi manusia saat handoff. Masing-masing kemudian
mencapai `STOPPED` saat data manusia dibuat invalid pada gerakan berikutnya.
Dijkstra juga lulus saat simulasi dimulai tanpa kamera. Launch Planning dari
instalasi memuat graf workspace dan berhenti normal. Hasil ada di
`/tmp/cra-obb-transform-hc0YXS/` dalam container.

Di terminal container, dari akar workspace:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select planning --symlink-install
for pkg in msgs cra simulation motion planning; do
  source install/"$pkg"/share/"$pkg"/package.bash
done
ros2 pkg executables planning
python3 -c 'import cra_planning_native as core; print(core.__file__)'
```

### Migrasi iterasi IK dan penilaian lintasan RRT

`PositionIkSearch` menyimpan iterasi IK di C++. Satu panggilan menjalankan
forward kinematics dan membaca posisi serta Jacobian dalam frame CRA
sebelum memperbarui joint. Generator Python tetap menjeda setiap iterasi
untuk memeriksa deadline dan revisi. Generator juga mengembalikan state
joint MuJoCo saat selesai atau dibatalkan.

`scorePathClearance()` memeriksa edge dan mengukur clearance minimum pada
sampel lintasan. Adapter tetap memakai collision checker yang sama.
`effectiveClearancePreference()` membatasi preferensi berdasarkan clearance
di start dan goal. `compareClearance()` menerima kandidat hanya jika
clearance meningkat dan panjangnya masih di bawah batas yang berlaku.
Worker masih mengatur pemanggilan pencarian dan validasi akhir.

`canonicalCapsules()` memakai aturan validasi yang sama dengan monitor ROS
dan mengurutkan kapsul berdasarkan ID untuk perbandingan snapshot.
Build, suite tes, dan MuJoCo untuk perubahan ini ditunda sesuai permintaan.
Hasil verifikasi bagian sebelumnya berlaku untuk build sebelum migrasi ini.

### Konteks pencarian dan pembersihan program

`graphSearchContextIssue()` mengecek apakah pencarian graf masih berlaku
untuk target, posisi awal, dan status Motion saat ini. `rrtAdmissionIssue()`
menerapkan syarat mode planner, konteks percobaan, dan kesegaran input
sebelum worker RRT dipanggil. Manager Python masih memiliki state dan
memutuskan tindakan setelah menerima alasan dari C++. `graphRetryReason()`
mempertahankan perbedaan antara snapshot kedaluwarsa dan perubahan scene.

Dua metode `PathPlanner` tanpa pemanggil di workspace dihapus.
Demo A* statis dan replanning offline memakai satu executable
`path_planner`. Mode `--graph-only` menggunakan `--graph`, `--model`,
`--config`, `--start-index`, dan `--goal-index`. Mode ini menerima graf
tanpa array posisi end-effector seperti demo A* sebelumnya.
Build dan pengujian perubahan ini masih menunggu.

### Sertifikasi RRT dan pembersihan adapter

Pemeriksaan akhir RRT sekali jalan berjalan di C++ melalui
`certifyRrtPath()`. Fungsi ini memeriksa semua konfigurasi, lalu edge
dalam arah lintasan. Callback masih memakai collision checker yang sama
dan mencatat alasan penolakan. Pada RRT bersesi, coordinator tetap
memvalidasi kandidat dengan snapshot terbaru sebelum penerimaan.

Metrik panjang lintasan RRT dan demo offline memakai `jointPathLength()`.
Helper Python yang menduplikasi perhitungan itu dihapus. Tes OBB sekarang
memanggil `robot_human_collision()` seperti runtime, sehingga adapter lama
dan binding Python khusus untuk OBB yang sudah ditransformasi dihapus.
Override `joint_path_speed` yang tidak dideklarasikan oleh PlanningNode
juga dihapus dari launch. Build, tes, dan MuJoCo untuk perubahan ini
ditunda sesuai permintaan.

### Pengurangan modul Python

Pemanggil mode planner dan progres eksekusi sekarang memakai binding C++
langsung. `planner_modes.py`, `execution_progress.py`, dan
`path_diagnostics.py` dihapus setelah fungsi yang dipakai dipindahkan.
Persiapan lintasan memakai binding yang menjalankan interpolasi dan
memanggil validasi terhadap lintasan hasil interpolasi.

`search_steps.py` dan `rrt_validation.py` digabung ke
`path_validation.py`. Generator tetap menyediakan titik jeda untuk
pemeriksaan collision bertahap. Tes serta probe diarahkan ke import dan
file sumber baru. Build, tes, simulasi, dan pengukuran performa ditunda.

### Orkestrasi grafik dan state Motion di C++

`RoadmapRoute` menjalankan A*/Dijkstra dari pemeriksaan endpoint,
pencarian optimistis, sertifikasi kandidat, sampai fallback ke edge
lokal. Satu pemanggilan `advance()` menjalankan paling banyak satu
pemeriksaan collision. Adapter Python masih menyediakan checker yang
terikat ke snapshot, sink log, dan generator untuk timer ROS.

`MotionExecutionState` menyimpan status Motion, perintah yang sedang
menunggu balasan, waktu pengiriman, dan kepemilikan STOP. Balasan Motion
memperbarui state tersebut di C++. State target, lintasan aktif, pilihan
recovery dan pengiriman melalui topik masih dikelola oleh adapter Python.
Di RRT, tree C++ sekarang menambahkan node yang lolos pemeriksaan
dan menyertifikasi edge cabang dalam arah eksekusi. Python masih mengelola
worker, sampling acak, dan trace. Launch CRA masih memakai entry point Python.

Build Release dan 430 tes Planning lulus. Empat probe MuJoCo headless
mencapai `COMPLETED` melalui A*, Dijkstra tanpa kamera saat startup,
fallback RRT setelah `NO_GRAPH_PATH`, dan RRT dengan perubahan revisi
manusia saat handoff. Semua probe mencapai `STOPPED` ketika data manusia
yang sudah valid dibuat invalid pada gerakan berikutnya. Handoff RRT
lolos dari revisi 25 ke 28. Launch Planning memuat graf workspace dan
berhenti normal. Log ada di `/tmp/cra-native-route-O1IzFn/` dalam container.

### Sertifikasi konfigurasi robot

`certifyRobotState()` mengatur urutan pemeriksaan satu konfigurasi.
Jika pengecekan manusia aktif, observasi harus masih segar sebelum FK.
Setelah konfigurasi diterapkan, kontak MuJoCo diperiksa sebelum jarak
OBB–kapsul. Adapter Python masih menyediakan cache laporan manusia dan
merekam detail penolakan. `robotGeometryKey()` membentuk kunci pose dan
dimensi OBB langsung dari data MuJoCo dengan nilai byte yang persis.
Pemeriksaan lintasan sinkron dan bertahap memakai traversal waypoint lalu
edge yang sama, dengan pemeriksaan snapshot tambahan pada mode bertahap.

Build Release dan 430 tes Planning lulus. Empat probe MuJoCo headless
mencapai `COMPLETED` melalui A*, Dijkstra tanpa kamera saat startup,
fallback RRT dari `NO_GRAPH_PATH`, dan RRT dengan revisi manusia berubah
saat handoff. Keempatnya mencapai `STOPPED` setelah input manusia dibuat
invalid. Laporan tersimpan di `/tmp/cra-native-cert-sVMmG6/` dalam container.

### Siklus kerja worker RRT

`runRrtJob()` di C++ memulihkan snapshot melalui adapter, memeriksa
kelayakan job, menjalankan callback pencarian atau validasi, lalu memeriksa
kembali deadline dan kesegaran sebelum hasil boleh keluar. Validasi handoff
menginterpolasi lintasan dengan feedback start terbaru dan memeriksa
waypoint serta edge langsung dari C++. Adapter mengisi detail penolakan
dan transportasi antarproses.

Koordinator memakai `assessRrtDelivery()` untuk menolak hasil kedaluwarsa
atau start yang bergeser. Jika revisi scene berubah, hasil menyimpan revisi
lama sehingga manager harus melakukan validasi ulang. Proses worker, pemilihan
instance sesi, dan trace RViz masih di Python.

Build Release, 430 tes Planning, dan empat probe MuJoCo headless lulus.
Probe RRT dengan kapsul bergerak lolos validasi ulang dari revisi 25 ke 29
sebelum Motion mencapai `COMPLETED`. Keempat probe mencapai `STOPPED`
ketika input manusia dibuat invalid pada gerakan berikutnya.
Laporan tersedia di `/tmp/cra-rrt-native-job-RKxzk8/` dalam container.

### State koordinator RRT dan snapshot graf

`RrtCoordinatorState` menyimpan urutan percobaan, jeda retry, deadline sesi,
dan alasan penolakan job yang sedang berjalan. Pencarian dan validasi
mengambil anggaran dari deadline permintaan dan expiry snapshot yang sama.
Worker Python masih mengirim serta menerima job lewat satu proses terisolasi.

`GraphGoalAttempts` menghitung goal joint unik untuk pencarian blocking
dan incremental. A* dan Dijkstra memakai graf native immutable yang sama,
dengan cache collision masing-masing. `sameObstacleState()` membandingkan
pose, ukuran, dan mask scene pada array MuJoCo langsung. Gate data manusia
dan kesamaan snapshot tetap menentukan kapan kegagalan graf berlaku.

Build Release, 430 tes Planning, dan empat probe MuJoCo headless lulus.
Probe Dijkstra dimulai tanpa data kamera. Graf terputus memakai RRT setelah
`NO_GRAPH_PATH`; probe RRT dengan manusia bergerak lolos validasi ulang
dari revisi 25 ke 29. Semua mencapai `COMPLETED`, kemudian `STOPPED` saat
input manusia dibuat invalid pada gerakan berikutnya. Laporan tersedia di
`/tmp/cra-native-coordinator-QyIe5C/` dalam container.

### State pemilihan goal

`GoalSelectionState` menyimpan goal joint terakhir, cache IK, dan
riwayat retry berdasarkan target, jendela clearance, revisi, serta posisi
awal. Workspace incremental mengambil salinan state tersendiri. Reset
target pada satu workspace tidak mengubah state workspace lainnya.
Pembentukan titik pendekatan IK dan alasan penolakan goal graf juga
berjalan di C++. Generator Python masih mengatur jeda dan memanggil
collision checker untuk setiap kandidat yang akan dipertimbangkan.

Build Release dan 430 tes Planning lulus. Lima probe MuJoCo headless
mencapai `COMPLETED`, lalu `STOPPED` saat input manusia dibuat invalid
pada gerakan berikutnya. Pada graf yang tidak memiliki sampel untuk
target, goal tercatat berasal dari `IK` dan lintasan dari `RRT_CONNECT`.
Laporan tersimpan di `/tmp/cra-native-goal-state-cLgMFE/` dalam container.

### Pembersihan adapter geometri dan proyeksi

`human_collision.py` dihapus. Parser snapshot, laporan OBB–kapsul, dan
binding geometri sekarang ada di `src/python/human_collision_bindings.cpp`.
Cache laporan dan orkestrasi snapshot masih di adapter collision Python.
`visualization/projection.py` juga dihapus. Worker RRT dan RViz memakai
proyeksi FK C++ dari `goal_selection.cpp` dengan transformasi CRA yang
diberikan pemanggil dan data MuJoCo privat masing-masing. Probe, benchmark,
dan tes merujuk ke implementasi yang baru.

Build Release dan 430 tes Planning lulus. Lima probe MuJoCo headless
mencapai `COMPLETED`, lalu `STOPPED` setelah input manusia dibuat
invalid. Probe gap graf juga menghasilkan goal IK dan lintasan
RRT-Connect. Laporan tersedia di `/tmp/cra-native-geometry-bindings-d1U8Hw/`
dalam container.

### Monitor kapsul tanpa modul Python

`human_capsule_monitor.py` dihapus setelah callback Planning menggunakan
binding monitor langsung. Snapshot runtime membawa kapsul dan batas umur
di C++. Binding membaca geometri setelah frame dan timestamp lolos saringan,
sehingga pesan duplikat tetap tidak memperbarui umur data.
Dataclass untuk input sintetis dan serialisasi eksperimen berada di `test/`.

Build Release dan 430 tes Planning lulus. Lima probe MuJoCo headless
mencapai `COMPLETED`, lalu `STOPPED` saat data manusia dibuat invalid.
Probe gap graf menggunakan goal dari IK dan lintasan RRT-Connect.
Laporan tersedia di `/tmp/cra-native-human-monitor-N7ewVd/` dalam container.

### Loader roadmap dan kepemilikan state runtime

`loadRoadmap()` membaca array numerik joint, posisi end-effector, edge,
dan biaya langsung dari NPZ dengan libzip. PathPlanner dan demo A* statis
memakai loader C++ yang sama. Demo statis tetap menerima graf tanpa
`joint_eof`. Pembacaan NPZ untuk visualisasi dan pembuatan graf berada
di alat Python.

`PlanningRuntimeState` memiliki target, generasi target, dan flag fault
serta pemulihan. Generasi berubah hanya setelah checker menerima posisi
target. Adapter Python masih mengatur pembatalan job dan invalidasi
lintasan sesudah commit target.

`RrtSessionStore` memilih dan memegang sepasang pohon native per
percobaan serta generasi target. Worker Python masih memakai
`ProcessPoolExecutor` untuk transport dan menampung adapter sampling
serta trace. Launch tetap menggunakan PlanningNode Python selama
lapisan runtime ROS dan transport itu belum dipindah. Build dan tes
untuk perubahan ini ditunda sesuai permintaan.

### Konteks collision dan worker mandiri

`CollisionContext` memuat serta memiliki model dan data MuJoCo di C++.
Salinan untuk pencarian memiliki model, data, pose obstacle, mask, dan
snapshot manusia sendiri. Pemeriksaan state dan edge menggunakan kernel
collision yang sama tanpa callback Python. Scene tanpa pengecekan kapsul
memerlukan status EMPTY atau kebijakan simulasi eksplisit beserta expiry.

`RrtWorker` menerima salinan scene, mencari pada satu thread C++,
mendukung pembatalan, dan mengembalikan kandidat dengan revisi scene.
Thread memeriksa deadline dan kesegaran pada sampling state serta edge.
Binding menyediakan API ini untuk integrasi berikutnya. Jalur launch yang
aktif masih memakai koordinator proses Python. Worker baru belum
menggantikan jalur tersebut dan belum memancarkan trace RViz. Node ROS C++
dan perpindahan seluruh recovery masih belum selesai. Build dan pengujian
untuk komponen baru ini ditunda sesuai permintaan.

### Integrasi validasi worker native

Koordinator default mengirim job validasi ke `RrtWorker` melalui
binding `src/python/rrt_worker_bindings.cpp`. Thread C++ memulihkan obstacle dan observasi dari
snapshot yang sama, mengganti start dengan feedback yang disertakan,
menginterpolasi, dan memeriksa semua state lalu edge. Hasil membawa revisi
sertifikat serta indeks penolakan. Koordinator tetap memeriksa freshness
dan konteks sebelum mengirim hasil ke manager.

Job pencarian dengan trace dan sesi persisten masih memakai proses
Python. Executor yang diinjeksi tes tetap memakai kontrak transport lama.
Node ROS C++ dan pemindahan recovery belum selesai. Integrasi thread
validasi ini belum dibangun atau diuji sesuai permintaan penundaan build.

### Penghapusan adapter roadmap dan transport validasi

`planning/algorithms/roadmap_search.py` dihapus setelah kelas
`RoadmapPlanner`, iterator incremental, dan cache dipasang langsung
melalui binding C++. Pemanggil runtime, offline, dan tes memakai kelas
native yang sama. Callback checker scene masih berasal dari adapter
collision Python.

`planning/native_worker.py` juga dihapus. Adapter future untuk job
validasi berada di `src/python/rrt_worker_bindings.cpp`; payload Python
dibaca di thread ROS sebelum thread pencarian menerima data C++.
Worker native mempertahankan sesi RRT dan RNG antar-slice serta
menyertifikasi ulang cabang saat revisi berubah. Integrasi pencarian
dengan trace dan node ROS penuh masih tertunda. Build dan simulasi
untuk perubahan ini belum dijalankan sesuai instruksi.

### Iterator validasi native dan pengiriman pencarian

`planning/path_validation.py` dihapus. Iterator pemeriksaan bertahap,
jalur sinkron, dan pemadatan detail kegagalan dipasang dari
`src/python/path_validation_bindings.cpp`. State traversal tetap di
`PathValidation`; pengecekan scene memanggil checker yang dipakai
permintaan tersebut.

Pencarian RRT tanpa trace, backward probe, atau preferensi clearance
dikirim ke thread native. Job dengan fitur tersebut masih memakai worker
proses agar fitur eksperimen yang ada tetap tersedia. Thread native
mempertahankan pasangan pohon dan RNG untuk sesi persisten. Snapshot
baru memerlukan sertifikasi rantai cabang sebelum edge dapat dipakai.
Pencarian yang mencapai batas waktu slice menghasilkan SEARCH_PAUSED.
Migrasi node ROS dan keseluruhan recovery masih belum selesai. Perubahan
bagian ini belum dibangun atau diuji.

### Pohon RRT native untuk playback

Worker C++ menyediakan proyeksi FK untuk node start/goal tree dan lintasan
hasil. Jumlah node tampilan dibatasi oleh konfigurasi visualisasi.
Backward sampling memakai proyeksi dari konteks MuJoCo privat yang sama.
Kegagalan proyeksi tercatat terpisah dari hasil pencarian.

Playback tanpa kandidat ditolak dapat menggunakan worker native.
Tampilan diberi label `RRT native tree snapshot` karena urutan event
playback dibentuk dari snapshot pohon, bukan rekaman kronologis sampling.
Mode live, kandidat ditolak, dan preferensi clearance masih menggunakan
jalur proses sebelumnya. Node ROS C++ dan pemindahan seluruh recovery
belum selesai. Perubahan ini belum dibangun atau diuji.

### Trace kronologis dan progres live native

`RrtTrace` mencatat urutan sampling, pemilihan tetangga, ekspansi,
CONNECT, dan kandidat ditolak. Event per node mengacu pada waktu
pencatatan sebenarnya dalam sesi. Jumlah event dibatasi konfigurasi
dan pencatatan diteruskan antar-slice. Proyeksi akhir memakai cache
FK untuk konfigurasi identik.

Worker memiliki mailbox snapshot progres dengan mutex dan penggantian
paket lama. Thread pencarian memakai try-lock sehingga publikasi yang
tidak bisa masuk dilewati. Frekuensi snapshot dibatasi konfigurasi RViz.
Binding mengembalikan koordinat joint untuk diproyeksikan oleh
`LiveProjection` pada data MuJoCo visualisasi tersendiri.

Pencarian tanpa preferensi clearance sekarang diarahkan ke worker native,
termasuk mode live, playback, dan backward sampling. Worker proses lama
masih dipakai untuk pencarian dengan preferensi clearance serta executor
yang diinjeksi alat uji. Launch ROS dan sebagian recovery masih Python.
Build, tes, dan simulasi perubahan ini belum dijalankan.

### Tata letak alat Python

`planning/offline/` menampung pembuatan workspace dan GNG, visualisasi
workspace, pemeriksaan graf statis, serta demo replanning.
`planning/diagnostics/rrt_replay.py` menyediakan replay.
Entry point ROS 2 untuk alat yang berfungsi tetap dipasang oleh CMake.
Class `PlanningVisualizer` dipakai oleh node utama dan replay.
Executable lama `planning_visualizer` dihapus karena modul itu tidak
memiliki fungsi `main()`.

Launch `test_collision_filter.launch.py` memakai executable
`collision_filter` untuk memeriksa node dan edge dari NPZ dan melaporkan
jumlah yang valid. Pemeriksaan berjalan offline dengan obstacle statis
pada model MuJoCo.

Instalasi bersih melalui ament lulus 423 tes. Enam CLI alat lulus uji
`--help`. Launch pemeriksaan graf melaporkan dua node dan satu edge valid
pada fixture, dan probe fallback RRT mencapai `COMPLETED` kemudian
`STOPPED` setelah input manusia sintetis menjadi invalid. Instalasi
workspace dengan `--symlink-install` juga berhasil dibangun ulang.

A* dan Dijkstra memakai binding `src/python/roadmap_bindings.cpp`.
Implementasi prioritas, traversal, serta validasi isi graf berjalan di C++.
Build lulus 423 tes. Laporan A*, Dijkstra, dan fallback RRT dari build ini
tersimpan di `/tmp/cra-native-graph-modes-B9XEZY/` dalam container.
Ketiga mode mencapai `COMPLETED` lalu `STOPPED` saat input manusia sintetis
dibuat invalid pada gerakan berikutnya.


## Kelanjutan migrasi runtime — 12 Desember 2026

### Perubahan source yang sudah dihubungkan

| Tanggung jawab | Implementasi utama | Pemanggil saat ini |
| --- | --- | --- |
| Pemilihan goal graf, retained goal, ranking clearance, cache dan retry IK | `include/planning/path/goal_search.hh`, `src/path/goal_search.cpp` | `GoalSelector.candidates_steps()` melalui `GoalSearchIterator` |
| Pencarian graf beserta percobaan node perantara dan sertifikasi akhir | `include/planning/path_planner.hh`, `src/path_planner.cpp` | `PathPlanner.plan_steps()` melalui `ExecutionRouteIterator` |
| Contact retreat dan human-margin retreat | `CollisionContext::contactRetreat()` / `marginRetreat()` dengan `recovery_paths.cpp` | Adapter `PathPlanner` melalui `src/python/collision_payload.cpp` |
| RRT dengan preferensi clearance | `RrtWorker::improveClearance()` dan `selectClearancePath()` | `NativeRrtWorker` dari koordinator shadow/fallback |
| Snapshot MuJoCo privat | `CollisionContext::copyOf()` dan `clone()` | Request goal/graf dan worker RRT |

Setiap request graf dan goal memegang model/data MuJoCo miliknya sendiri.
`GoalDataset` berisi array graf yang dibagi antarsnapshot selector tanpa
menyalin ulang pada setiap tahap generator. Iterator memeriksa revisi live
sebelum hasil dapat diteruskan. Data manusia pada konteks tetap memakai
batas umur aslinya. Perubahan ini belum membuktikan peningkatan performa.

`planning/rrt_shadow.py` tidak lagi membuat `ProcessPoolExecutor` atau queue
multiprocessing. Produksi selalu mengirim pencarian dan validasi ke worker
C++. Executor opsional dipertahankan untuk pengujian koordinator. Identitas
PID worker kini sama dengan node karena isolasinya berupa thread dengan
konteks collision terpisah.

Preferensi clearance memakai baseline yang sudah valid, satu pencarian
berpagar clearance, pembatasan tambahan panjang lintasan, dan sertifikasi
akhir dengan batas collision utama. Pohon pencarian preferensi terpisah
sehingga sesi persisten dan trace baseline tidak ditimpa. Budget seleksi
dibatasi oleh deadline seluruh job; preferensi tidak memperpanjang snapshot.

### Python yang dilepas dari jalur produksi

- `planning/algorithms/rrt_connect.py` dilepas. Adapter callback untuk checker
  sintetis ditempatkan di `test/rrt_test_adapter.py`.
- `planning/algorithms/clearance_preference.py` dilepas. Adapter penguji
  berada di `test/clearance_test_adapter.py`; keputusan pemilihan baseline
  dan kandidat memakai fungsi C++ yang sama dengan produksi.
- Implementasi callback job sebelumnya hanya berada di
  `test/rrt_job_fixture.py` untuk menjaga bahan regresi lama.
- Probe FK/IK khusus tes berada di `test/goal_ik_fixture.py`.
- Trace tampilan dipindah ke `planning/visualization/rrt_trace.py`.
- Profiler pasif dipindah ke `planning/diagnostics/profiling.py`.

Adapter dalam `test/` tidak dipasang sebagai runtime package. Pemindahan
adapter tes tidak berarti jumlah kode tes hilang. Algoritma dan konteks
produksi yang menggantikan adapter berada di C++ sebagaimana tabel di atas.

### Migrasi penuh belum selesai

`planning_node.py`, orkestrasi `planning_manager.py`, pengaturan slice dan
snapshot `astar_execution.py`, adapter koordinator `rrt_fallback.py` /
`rrt_shadow.py`, serta permukaan checker Python masih dipakai launch.
`path_planner.py` dan `goal_selection.py` kini lebih kecil tetapi masih
menyediakan adapter dan pembacaan konfigurasi. Jangan menghapus modul
tersebut sebelum pemanggil ROS dan manager native menggantikannya.

Target berikutnya adalah mengganti orkestrasi manager dan entry point ROS
secara utuh dengan C++, lalu menghapus adapter runtime Python. Urutan
STOP/RELEASE/EXECUTE, pembatalan pencarian, validasi human terbaru, dan
konfigurasi YAML harus tetap terhubung sebelum launch dialihkan.

### Status verifikasi revisi ini

Sesuai arahan pengguna, **tidak menjalankan build, unit test, kamera,
atau MuJoCo** untuk perubahan di bagian ini. Tidak ada klaim parity runtime
atau keberhasilan kompilasi. CMake dan pemanggil source telah diperbarui. Binding goal, graf, payload
collision, clearance, dan worker RRT dipisah menurut tanggung jawabnya di
`src/python/`. Recovery collision berada di `src/collision/collision_recovery.cpp`.
Folder ini menyediakan kompatibilitas sementara; runtime inti di `planning_core`
tidak bergantung pada Python.

Tes yang memalsukan callback Python, waktu `time.monotonic`, PID child
process, atau solver IK Python perlu disesuaikan untuk jalur native. Import
fixture sudah dipindah; mock terhadap fixture tidak lagi mengendalikan
algoritma produksi. Tes tersebut belum boleh dijadikan bukti bahwa jalur
native benar. Pertahankan assertion perilakunya saat mengubah harness,
kemudian jalankan verifikasi setelah migrasi siap.


## Siklus manager dan koordinator fallback native

Perubahan source berikut melanjutkan migrasi runtime. **Belum dibangun atau
diuji.** Entry point ROS tetap Python sampai seluruh layanan penggantinya
tersedia; penambahan core C++ tidak berarti launch sudah memakai rclcpp.

| Perilaku | Core C++ | Adapter sementara |
| --- | --- | --- |
| Urutan satu siklus manager | `runPlanningCycle()` dalam `src/planning_cycle.cpp` | `PlanningManager.step()` hanya memanggil `run_planning_cycle(self)` |
| Persiapan, pemeriksaan terakhir, RELEASE dan EXECUTE | `dispatchReadyPath()` dalam file yang sama | `_dispatch_ready_path()` meneruskan ke core |
| Nilai keputusan action/status/path | `PlanningDecision` di `include/planning/planning_cycle.hh` | Binding mempertahankan `.path` sebagai array NumPy atau None |
| State konfigurasi, human guard, recovery, fallback, dan receipt time | `PlanningRuntimeState` di `planning_manager.hh` / `.cpp` | Properti kompatibilitas di `src/python/runtime_state_bindings.cpp` |
| Readiness feedback, obstacle, EMPTY dan kebijakan kamera simulasi | Metode `PlanningRuntimeState` | Wrapper jam monotonic dari pemanggil |
| Polling, kelanjutan sesi, retry validasi, repair dan delivery fallback | `pollRrtFallback()` di `src/rrt/rrt_coordinator.cpp` | `RRTFallbackCoordinator._poll()` hanya meneruskan pemanggilan |
| Pemilihan scene OBSERVED, EMPTY atau SIMULATION_CAMERA_OPTIONAL | `selectRrtScenePolicy()` | `capture_fallback_scene()` membaca payload checker |

`PlanningCyclePort` dan `RrtFallbackPort` merupakan antarmuka layanan dengan
nilai C++ biasa. Core tidak menyimpan `py::object`, mengimpor modul Python,
atau memublikasikan pesan Motion. Adapter di `src/python/` masih menghubungkan
layanan lama ke antarmuka tersebut. Ketika node native dibuat, implementasi
port native harus menggantikan adapter ini; jangan menganggap pemanggilan
balik ke Python sudah hilang dari seluruh pipeline.

State yang dipindah ke `PlanningRuntimeState` memiliki satu penyimpanan C++.
Penulisan dari adapter lama memakai properti yang sama. Snapshot flag siklus
manager dibaca langsung dari state ini; array lintasan diambil saat diperlukan.
Default yang sudah ditangani constructor native dilepas dari `__init__` Python.
Nilai yang berasal dari opsi constructor dan YAML tetap melewati validasi lama.

Alur siklus mengikuti pemeriksaan STOP acknowledgement, kondisi kamera RRT,
human/obstacle guard, failure reason, fault/recovery, batas waktu command,
freshness input, recovery certificate, target, lalu pemilihan pencarian atau
dispatch. Jalur siap masih melalui pemeriksaan start, persiapan lintasan,
validasi human terakhir dan readiness sebelum RELEASE/EXECUTE.

Koordinator fallback mempertahankan satu job aktif dan satu mailbox hasil.
SEARCH_PAUSED meneruskan sesi pada snapshot baru. Kegagalan validasi geometris
meminta repair; perubahan konteks membatalkan penggunaan hasil lama. Delivery
menyimpan revisi dan expiry sertifikat aslinya. Perubahan revisi setelah
validasi tetap menghasilkan kandidat yang harus diperiksa lagi oleh manager.

Pekerjaan yang masih memakai Python mencakup input/publikasi ROS, penyiapan
request graf dan RRT pada manager, human guard dan retained-route validation,
layanan recovery serta adapter collision. Modul tersebut masih memiliki
pemanggil aktif dan belum dihapus. Observer shadow juga masih menyediakan
orkestrasi diagnostik; pencarian worker-nya tetap native.

Build, tes unit, MuJoCo headless, dan kamera tidak dijalankan pada perubahan
ini sesuai instruksi pengguna. Pemindahan state dan keputusan ke C++ belum
menjadi bukti parity perilaku. Angka verifikasi dari revisi sebelumnya tidak
berlaku untuk source ini.
