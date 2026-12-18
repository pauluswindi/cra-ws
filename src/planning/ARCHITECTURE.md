# Arsitektur Planning CRA

**Status verifikasi — 12 Desember 2026.** Runtime produksi C++ dan binding
default berhasil dibangun di container `cra-humble`. Dua probe ROS headless
menjalankan executable native → Motion C++ → MuJoCo sampai COMPLETED.
Ini bukan bukti parity seluruh tes lama atau validasi keselamatan dengan
kamera/manusia nyata. Rincian dan batas pengujian ada di bagian berikutnya.

## Mulai membaca dari sini

| Pertanyaan | File utama |
| --- | --- |
| Bagaimana input dan output ROS bekerja? | `src/planning_node.cpp` |
| Siapa memiliki state, model collision, graf, dan worker? | `include/planning/runtime.hh`, `src/planning_runtime.cpp` |
| Bagaimana joint, target, obstacle, human, dan balasan Motion diperbarui? | `src/planning_runtime.cpp` |
| Kapan harus STOP, menunggu, RELEASE, atau EXECUTE? | `src/planning_manager.cpp` |
| Mengapa human atau obstacle menahan lintasan? | `src/planning_safety.cpp` |
| Kapan A*, Dijkstra, atau RRT digunakan? | `src/graph/route_coordinator.cpp`, `src/planner_modes.cpp` |
| Bagaimana hasil RRT diterima atau diperiksa ulang? | `src/rrt/rrt_coordinator.cpp` |
| Bagaimana recovery dilakukan? | `src/planning_safety.cpp`, `src/path/recovery_paths.cpp` |
| Di mana YAML dibaca dan divalidasi? | `src/planning_config.cpp` |
| Di mana node dan edge dicari? | `src/path_planner.cpp`, `src/graph/` |
| Di mana sampling dan CONNECT dilakukan? | `src/rrt/rrt_connect.cpp`, `rrt_session.cpp`, `rrt_worker.cpp` |
| Bagaimana goal graf dan IK dipilih? | `src/path/goal_search.cpp`, `goal_selection.cpp` |
| Bagaimana OBB robot dan human capsule diperiksa? | `src/collision/` |
| Mengapa RViz tampil berbeda? | `planning/visualization/debug_node.py` dan modul visualisasi lain |

`PlanningRuntime` mengimplementasikan `PlanningCyclePort` dan `RrtFallbackPort`
dengan data C++ miliknya sendiri. Port tidak memanggil manager atau worker
Python pada executable produksi. `PlanningRuntimeState` menyimpan lifecycle
Motion, flag human/recovery, timestamp input, dan status. `PlanningDecision`
membawa action, status, dan optional lintasan kepada adapter ROS.

## Alur satu target

1. Node memetakan nama lima joint dan memvalidasi frame target/obstacle.
   Transformasi target memakai basis CRA yang sama dengan `FrameTransform`.
2. `HumanCapsuleMonitor` memvalidasi frame, stamp, umur data, dan kapsul.
   Runtime memperbarui geometri tanpa menganggap timestamp baru sebagai
   perubahan posisi obstacle.
3. `runPlanningCycle()` memeriksa acknowledgement STOP, kamera, guard lintasan,
   fault/recovery, freshness input, dan target sebelum pencarian atau dispatch.
4. `graph/route_coordinator.cpp` membuat snapshot goal dan graf yang privat. Scheduler
   memberi slice pencarian sesuai YAML. A* dan Dijkstra memakai implementasi
   native yang sama untuk program, simulasi, dan harness penelitian.
5. Kegagalan atau budget graf ditangani sesuai mode/fallback saat ini.
   `NO_GRAPH_PATH` pada mode combined yang menyediakan RRT dapat langsung
   memicu RRT; jalur ini mengikuti kebijakan source sebelum migrasi.
6. Worker RRT memiliki model/data MuJoCo, dua pohon, RNG, dan snapshot sendiri.
   Slice yang paused bisa diteruskan. Cabang pada revisi baru harus disertifikasi.
7. Kandidat RRT divalidasi pada snapshot baru. Sertifikat menyimpan revisi,
   start, expiry, sequence, dan target generation. Hasil job lama tidak menjadi
   delivery untuk request target baru.
8. Jalur siap tetap melewati persiapan dan validasi terbaru sebelum RELEASE
   dan EXECUTE. Hanya node C++ yang memublikasikan command Motion.

Untuk **pencarian gagal**, mulai dari reason di `graph/route_coordinator.cpp` atau
`rrt/rrt_coordinator.cpp`, lalu cek goal report dan collision certificate. Untuk
**jalur ditemukan tetapi belum bergerak**, mulai dari `planning_manager.cpp`,
readiness input, status Motion, dan validasi akhir.

## Batas safety yang dipertahankan pada source

- Cache sertifikat state native dibatasi konfigurasi
  `collision_checks.human_report_cache_size`. Freshness diperiksa sebelum
  memakai cache; perubahan obstacle/geometri menghapus isinya. Mode clearance
  presisi memakai key terpisah. Cache tidak memperpanjang umur data.
- Collision robot menggunakan OBB dan human capsule; pemeriksaan edge tetap
  menyampling konfigurasi joint. Visual mask XYZ bukan sertifikat robot.
- Umur snapshot tidak diperpanjang oleh pembaruan timestamp atau pergantian slice.
- UNKNOWN kamera memakai kebijakan bersama. Pengecualian hanya berlaku pada
  simulasi sesuai YAML. Pengamatan manusia sebelumnya dan latch retreat tetap
  memengaruhi apakah pengecualian boleh dipakai.
- Human margin retreat memakai pemeriksaan pasangan clearance yang tidak
  memburuk, geometri non-contact, dan STOP yang dimiliki Planning.
- Contact recovery tidak dipakai sebagai cara melewati human obstacle.
- Progress waypoint tetap berurutan. Kandidat progress segment harus melewati
  validasi lintasan sebelum cursor disahkan.
- `execute_path=True` dan kebijakan eksperimen
  `simulation_only_ignore_unknown=True` tetap tersedia pada parameter launch.
  Konfigurasi kamera tidak diubah.

Kesetaraan perilaku ini masih perlu diverifikasi; daftar di atas menjelaskan
jalur pemeriksaan yang ditulis, bukan hasil uji robot.

## Konfigurasi dan antarmuka

Konfigurasi utama tetap `src/cra/config/robot.yaml`. Launch tetap
`src/cra/launch/planning.launch.py`. Parameter path, timeout, execute_path,
profiling, dan override rrt_mode tetap ditangani node. Mode fallback RRT
masih dibatasi untuk simulasi.

| Topik | Arah / peran |
| --- | --- |
| `/joint_states` | Feedback joint |
| `/simulation/target_marker` | Target dalam frame CRA |
| `/simulation/obstacle_poses` | Pose obstacle dalam `mujoco_world` |
| `/vision/human/geometry` | Geometri human yang diperiksa monitor |
| `/motion/execution_status`, `/motion/failure_reason` | Balasan Motion |
| `/motion/stop_requested` | STOP / RELEASE |
| `/motion/joint_path` | Lintasan eksekusi |
| `/planning/status` | Status latched |
| `/planning/joint_path_preview` | Lintasan untuk tampilan |
| `/planning/runtime` | Telemetry native untuk debug dan RViz |
| `/planning/rrt/events`, `/planning/rrt_shadow` | Event RRT |
| `/planning/rrt/trace` | Snapshot visual native, bukan command |
| `/planning/rrt/visualization_requested` | Permintaan viewer untuk membatasi biaya visual |

Node debug mempertahankan topik marker workspace, GNG, robot/OBB, lintasan,
workspace graph mask, dan layer RRT yang digunakan RViz. Live/playback tetap
mengikuti YAML. Viewer memakai model MuJoCo terpisah untuk gambar robot dan
FK; tidak memasok hasil collision atau keputusan pencarian ke runtime.
Target/obstacle yang tidak berubah tidak memicu pembaruan mask berulang.
Progres live dikirim sebagai konfigurasi joint dan diproyeksikan pada proses
viewer Python; thread callback ROS Planning tidak menjalankan FK ribuan event
untuk gambar. Playback memakai hasil proyeksi worker. Pencatatan/proyeksi
visual untuk job baru dipagari oleh permintaan viewer.

## Struktur file program saat ini

```text
include/
└── planning/
    ├── collision/
    │   ├── collision_context.hh
    │   ├── collision_filter.hh
    │   ├── human_capsule_monitor.hh
    │   ├── human_geometry.hh
    │   └── obstacle_scene.hh
    ├── graph/
    │   ├── graph_search.hh
    │   ├── joint_graph.hh
    │   ├── roadmap_collision.hh
    │   ├── roadmap_data.hh
    │   ├── roadmap_route.hh
    │   └── roadmap_search.hh
    ├── path/
    │   ├── execution_progress.hh
    │   ├── goal_search.hh
    │   ├── goal_selection.hh
    │   ├── path_validation.hh
    │   └── recovery_paths.hh
    ├── rrt/
    │   ├── clearance_preference.hh
    │   ├── rrt_connect.hh
    │   ├── rrt_coordinator.hh
    │   ├── rrt_fallback.hh
    │   ├── rrt_session.hh
    │   ├── rrt_trace.hh
    │   └── rrt_worker.hh
    ├── joint_state.hh
    ├── path_planner.hh
    ├── planner_modes.hh
    ├── planning_cycle.hh
    ├── planning_manager.hh
    └── runtime.hh
src/
├── bindings/
│   ├── module.cpp
│   ├── research_bindings.cpp
│   └── visualization_bindings.cpp
├── collision/
│   ├── collision_context.cpp
│   ├── collision_filter.cpp
│   ├── collision_recovery.cpp
│   ├── human_capsule_monitor.cpp
│   ├── human_geometry.cpp
│   └── obstacle_scene.cpp
├── graph/
│   ├── a_star.cpp
│   ├── dijkstra.cpp
│   ├── graph_search.cpp
│   ├── joint_graph.cpp
│   ├── roadmap_collision.cpp
│   ├── roadmap_data.cpp
│   ├── roadmap_route.cpp
│   ├── roadmap_search.cpp
│   └── route_coordinator.cpp
├── path/
│   ├── execution_progress.cpp
│   ├── execution_state.cpp
│   ├── goal_search.cpp
│   ├── goal_selection.cpp
│   ├── path_validation.cpp
│   └── recovery_paths.cpp
├── rrt/
│   ├── clearance_preference.cpp
│   ├── rrt_connect.cpp
│   ├── rrt_coordinator.cpp
│   ├── rrt_fallback.cpp
│   ├── rrt_session.cpp
│   ├── rrt_trace.cpp
│   └── rrt_worker.cpp
├── path_planner.cpp
├── planner_modes.cpp
├── planning_config.cpp
├── planning_manager.cpp
├── planning_node.cpp
├── planning_runtime.cpp
├── planning_safety.cpp
└── planning_tools.cpp
planning/
├── diagnostics/
│   ├── __init__.py
│   └── rrt_replay.py
├── offline/
│   ├── __init__.py
│   ├── generate_workspace.py
│   ├── gng_workspace.py
│   ├── joint_graph.py
│   └── visualize_workspace.py
├── visualization/
│   ├── __init__.py
│   ├── debug_node.py
│   ├── planning_visualizer.py
│   ├── rrt_animation.py
│   ├── rrt_display.py
│   ├── rrt_trace.py
│   └── workspace_graph_mask.py
├── README_Testing_CRA_Planning.md
└── __init__.py
```

`include/` berisi header `.hh`. `src/` berisi implementasi native. Implementasi
A* dan Dijkstra tetap terpisah, dengan struktur traversal graf bersama.
`src/bindings/` hanya memiliki tiga file: registrasi modul, helper visualisasi,
dan harness penelitian native. Executable ROS menautkan `planning_core`
langsung dan tidak menggunakan binding atau interpreter Python.

## Python yang dipertahankan dan dilepas

Produksi Python hanya berisi visualisasi, replay/diagnostik, dan pembuatan
workspace/GNG offline. Pembuatan data GNG offline bukan runtime pencarian
lintasan atau eksekusi robot.

Modul lama `planning_node.py`, `planning_manager.py`, `path_planner.py`,
`goal_selection.py`, `astar_execution.py`, `rrt_fallback.py`, `rrt_shadow.py`,
dan `algorithms/collision_filter.py` sudah dilepas dari package yang dipasang.
Folder `planning/algorithms` tidak lagi ada. Probe state dan profiler lama
hanya berada di `test/legacy/planning_test_reference/` untuk bahan regresi. Ini bukan
backend alternatif yang bisa dipilih launch.

`path_planner` dan `collision_filter` untuk pemeriksaan offline sekarang
executable C++ dari `src/planning_tools.cpp`. Versi Python keduanya dihapus.
CLI pembuatan workspace, pelatihan GNG offline, dan replay tetap Python.

`cra_planning_native.NativePlanningRuntime` mengekspos runtime C++ yang sama
dengan node ROS untuk harness penelitian. Fixture yang mengimpor
`planning_test_reference` masih menguji permukaan lama. Mock solver/collision
Python serta probe ROS yang membuat node referensi **tidak membuktikan**
perilaku executable native. Jangan melaporkan hasil tes itu sebagai parity
native tanpa mengalihkan harness ke runtime/node baru.

## Perampingan file runtime dan binding

Pemisahan mengikuti tanggung jawab, bukan satu file untuk setiap adapter.
Algoritma A*, Dijkstra, dan RRT-Connect tetap terpisah supaya dapat dipelajari.

| Sebelumnya | Sekarang | Tanggung jawab |
| --- | --- | --- |
| `runtime.cpp`, `runtime_inputs.cpp` | `src/planning_runtime.cpp` | Kepemilikan runtime, pembaruan input dan progress |
| `planning_cycle.cpp` | `src/planning_manager.cpp` | Urutan keputusan STOP, tunggu, RELEASE dan EXECUTE |
| Implementasi state di `planning_manager.cpp` | `src/path/execution_state.cpp` | State Motion, target dan readiness |
| `runtime_guard.cpp`, `runtime_recovery.cpp` | `src/planning_safety.cpp` | Validasi lintasan aktif dan pemulihan |
| `runtime_routes.cpp` | `src/graph/route_coordinator.cpp` | Penjadwalan pencarian graf dan eskalasi fallback |
| `runtime_rrt.cpp`, `rrt/rrt_coordinator.cpp` | `src/rrt/rrt_coordinator.cpp` | Kebijakan RRT dan integrasinya ke runtime |
| `runtime_config.cpp` | `src/planning_config.cpp` | Pembacaan dan validasi YAML |
| 12 file `.cpp` binding produksi/kompatibilitas | 3 file `.cpp` di `src/bindings/` | API Python yang dipakai viewer dan riset native |

Header publik tetap dipertahankan: `planning_cycle.hh` mendeklarasikan port dan
keputusan siklus, `planning_manager.hh` mendeklarasikan state eksekusi, dan
`runtime.hh` mendeklarasikan pemilik runtime. Pemindahan implementasi tidak
mengubah antarmuka C++ ini.

Binding default menyediakan `project_configuration`, `geometry_local_box`,
dan `segment_box_distances` untuk viewer. Harness `NativePlanningRuntime`
menyediakan update input dan langkah runtime yang sama dengan node native;
state dan keputusan yang dibaca Python bersifat read-only. `HumanCapsule`
dan `HumanSnapshot` dapat dibuat sebagai nilai input riset. `expires_at`
menggunakan waktu monotonic dalam detik, sama dengan runtime; konstruksi nilai
ini bukan pengganti pengujian validasi pesan kamera pada node ROS.

Binding callback lama **dipindahkan**, bukan dihapus, ke
`test/legacy_bindings/`. Beberapa tes pembanding masih memakainya. Secara
default file tersebut tidak dikompilasi. Opsi CMake
`PLANNING_BUILD_LEGACY_TEST_BRIDGE=ON` mengganti modul default dengan API
kompatibilitas untuk tes lama; gunakan build/install terpisah. Kedua flavor
memiliki nama `cra_planning_native` yang sama dan bukan dua backend runtime.
Tes yang mengimpor `planning_test_reference` memerlukan flavor legacy ini.
Jangan menjalankannya pada modul default lalu menganggap import failure
sebagai kegagalan algoritma native. Pensiunkan bridge setelah assertion tes
pembanding dipindahkan ke harness native.

Perubahan pengelompokan mempertahankan body metode runtime. Helper kotak
visualisasi secara eksplisit menyalin center dan half-extents ke array NumPy
miliknya sendiri agar hasil tidak bergantung pada umur objek lokal C++.
Pengurangan jumlah file bukan bukti peningkatan FPS atau kecepatan pencarian.

## Build dan verifikasi yang masih harus dilakukan

CMake memasang node C++, kedua tool native, modul binding, dan node debug.
Dependency native tambahan tercatat di `package.xml`, termasuk rclcpp,
yaml-cpp, nlohmann JSON, Eigen, MuJoCo, dan libzip. SDK MuJoCo saat build masih
ditemukan dari instalasi modul MuJoCo yang digunakan workspace.

**Tidak menjalankan build, unit test, MuJoCo headless, atau kamera pada
migrasi ini**, sesuai instruksi pengguna. Pemeriksaan turn ini terbatas pada
source, referensi import/entry point, pemisahan runtime, dan format kode.
Inventaris source memastikan seluruh 49 entri `.cpp` pada kedua cabang CMake
menunjuk file yang ada. Binding default berisi 3 implementasi, bridge legacy
12 implementasi, dan package Python produksi tetap 15 file (termasuk
`__init__.py`). Tidak ditemukan import fixture legacy dari Python produksi.
Pemeriksaan ini bukan kompilasi atau pengujian perilaku.
Belum ada klaim sukses kompilasi, performa, atau parity STOP/RELEASE/EXECUTE.

Saat verifikasi dimulai, periksa berurutan: kompilasi bersih, graf terhubung,
graf terputus yang memicu NO_GRAPH_PATH → RRT, perubahan target saat worker
aktif, human mendekati lintasan, expiry kamera, recovery, lalu live/playback.
Bandingkan hasil Planner dan Motion; jangan memakai sekadar visual path
sebagai bukti robot mengeksekusi lintasan aman.

Catatan baseline dan hasil historis disimpan di
`test/results/PLANNING_MIGRATION_HISTORY.md`. Hasil lama di sana tidak berlaku
sebagai bukti untuk perubahan source terbaru.

## Hasil build dan probe native — 12 Desember 2026

Pengguna mengizinkan build dan dua skenario dasar setelah perampingan.
Build `colcon build --packages-select planning` dengan bridge legacy OFF lolos.
Dependency container `nlohmann-json3-dev` dilengkapi. Link `planning_node`
memakai signature CMake plain agar konsisten dengan `ament_target_dependencies`
pada Humble. Tidak ada perubahan algoritma, kamera, atau margin keselamatan.

Probe baru `test/verify_native_runtime_simulation.py` tidak mengimpor Planning
referensi Python. Probe menjalankan binary install Planning, Motion C++, dan
simulator MuJoCo pada domain 229 localhost. Dua node graf sintetis memakai
konfigurasi joint yang sama; hanya edge graf yang berbeda. Input manusia
UNKNOWN diizinkan oleh kebijakan simulasi; kamera tidak dijalankan.

| Skenario | Hasil Planner | Motion | Error joint akhir maksimum |
| --- | --- | --- | --- |
| Graf terhubung | GNG_ASTAR, satu lintasan dikirim | EXECUTING → COMPLETED | 0.01975 rad |
| Graf terputus | NO_GRAPH_PATH → RRT_CONNECT, satu lintasan dikirim | EXECUTING → COMPLETED | 0.01984 rad |

Error membandingkan feedback joint dengan endpoint lintasan yang benar-benar
dikirim, bukan pusat target Cartesian. Probe mensyaratkan COMPLETED setelah
pengiriman lintasan dan error < 0.03 rad. Durasi keseluruhan sekitar 6.85 dan
7.06 detik termasuk startup dan eksekusi; bukan waktu pencarian algoritma.
Log proses dan telemetry disimpan di `test/results/native_runtime/`.

`colcon test --packages-select planning` selesai tetapi CMake saat ini tidak
mendaftarkan unit test; hasil itu tidak berarti suite legacy dijalankan.
Dua probe headless di atas dijalankan secara eksplisit. Belum diuji: manusia
dinamis dekat robot, expiry kamera, pergantian target saat worker aktif,
STOP/recovery penuh, visual RViz/live/playback, dan robot fisik.

## Probe human sintetis native — 12 Desember 2026

`test/verify_native_runtime_simulation.py --human` lolos untuk kriteria terbatas:
STOP setelah kapsul masuk, nol EXECUTE selama fase terhalang, dan COMPLETED
setelah kapsul dijauhkan. Run akhir: respons status STOPPED 0.197 s, error joint
akhir maksimum 0.01960 rad. Runtime dan konfigurasi produksi tidak diubah.
Fixture goal tertutup dengan kapsul beririsan menguji HUMAN_TOO_CLOSE dan
pemulihan; belum jalan memutar RRT dengan start/goal valid. Bukti dan batas:
`test/results/native_runtime/human_block_recovery/SUMMARY.md`.

## Organisasi pengujian — 12 Desember 2026

Indeks pengujian ada di `test/README.md`. Tes instalasi aktif berada di
`test/native/`, benchmark helper visual di `test/benchmarks/`, pemeriksaan gaya
di `test/lint/`, dan catatan metode di `test/docs/`. Dua command aktif probe
native dan pembaca log tetap di root test untuk kompatibilitas pemakaian.
Tes/adapter runtime lama dan fixture JSON berada bersama di `test/legacy/`;
bridge opsional CMake tetap `test/legacy_bindings/`. Pytest default tidak
menelusuri legacy; pilihan ini tidak berarti seluruh assertion telah dimigrasi.
Cache dan template copyright yang selalu skipped dihapus. Bukti eksperimen
historis dipertahankan. Satu tes instalasi native lulus setelah pemindahan;
runtime, YAML, dan antarmuka ROS tidak diubah dalam perapian ini.
