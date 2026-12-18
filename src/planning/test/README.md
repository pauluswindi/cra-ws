# Pengujian Planning

Mulai dari sini untuk membedakan pengujian runtime C++ sekarang dari bahan
pembanding sebelum migrasi. Folder `test` tidak dipasang sebagai runtime ROS.

```text
test/
├── verify_native_runtime_simulation.py  # Probe native ROS → Motion → MuJoCo
├── gng_astar_debug.py                   # Pembaca log terminal; command lama tetap
├── native/                             # Tes instalasi package C++ saat ini
├── benchmarks/                         # Benchmark helper visualisasi aktif
├── lint/                               # Pemeriksaan gaya Python
├── docs/                               # Catatan algoritma/eksperimen terdahulu
├── legacy/                             # Tes, adapter, dan benchmark API lama
│   ├── planning_test_reference/         # Salinan runtime Python pembanding
│   └── fixtures/                       # Data rekaman yang dipakai tes pembanding
├── legacy_bindings/                    # Bridge C++ khusus API tes lama
└── results/                            # Bukti eksperimen, bukan source runtime
    └── native_runtime/                 # Bukti executable native saat ini
```

## Yang digunakan sekarang

Jalankan di container `cra-humble`, workspace `/home/lvinz/living-lab/cra_ws`.
Source ROS dan package yang diperlukan terlebih dahulu:

```bash
source /opt/ros/humble/setup.bash
for pkg in msgs cra planning simulation motion; do
  source install/"$pkg"/share/"$pkg"/package.bash || exit
done
python3 -m unittest discover -s src/planning/test/native -v
```

Probe headless membutuhkan mode simulation pada YAML. Tidak menjalankan kamera
atau robot fisik. Domain 229 memisahkan probe dari CRA yang berjalan normal.

```bash
ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1 python3 \
  src/planning/test/verify_native_runtime_simulation.py
ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1 python3 \
  src/planning/test/verify_native_runtime_simulation.py --human
```

Probe pertama memeriksa GNG_ASTAR dan NO_GRAPH_PATH → RRT_CONNECT sampai Motion
COMPLETED. Opsi `--human` memeriksa STOP, menunggu, dan pemulihan setelah kapsul
dijauhkan. Ini belum menguji jalan memutar dengan human tetap menghalangi.
Hasil run ulang mengganti log probe di subfolder `results/native_runtime` yang
bersesuaian. Baca JSON dan SUMMARY untuk batas kesimpulan.

Benchmark mask visual berada di `benchmarks/benchmark_workspace_graph_mask.py`.
Catatan metode di `docs/` dapat mengandung asumsi atau hasil historis; arsitektur
aktif tetap dijelaskan oleh `../ARCHITECTURE.md`.

## Mengapa legacy belum dihapus

Tes lama masih saling mengimpor adapter, fixture, dan runtime referensi. Belum
ada pengganti native untuk seluruh assertion collision, expiry, dan handshake.
Menghapus semuanya akan menghilangkan bahan pembanding, bukan sekadar kode mati.
`legacy/` dikecualikan dari penelusuran pytest default oleh `conftest.py`.
Untuk memeriksanya, pilih direktori itu secara eksplisit, memakai build/install
terpisah dengan `PLANNING_BUILD_LEGACY_TEST_BRIDGE=ON`. Sebagian probe ROS lama
masih perlu penyesuaian terhadap package yang dihapus; folder ini bukan suite
native yang sudah dijamin lulus. Keberhasilan tes legacy tidak membuktikan
perilaku node C++.

Bridge tersebut tidak ikut build default. Jangan memakai flavor legacy dan
modul default bersamaan pada environment Python yang sama.

## Perapian 12 Desember 2026

- Memindahkan skrip dan catatan menurut tanggung jawabnya, mempertahankan
  lokasi dua command yang aktif dipakai (`verify_native_runtime_simulation.py`
  dan `gng_astar_debug.py`).
- Memindahkan fixture JSON bersama tes yang membacanya; memperbarui pencarian
  root workspace dan referensi source terkait pemindahan.
- Menghapus cache `__pycache__` dan template `test_copyright.py` yang seluruh
  tesnya selalu skipped. Template itu tidak terdaftar dalam CMake atau dipanggil
  oleh source/launch; pemeriksaan gaya lain dipertahankan di `lint/`.
- Memperbarui tes instalasi: executable native dan viewer harus ada; runtime
  Python lama tidak boleh tersisa pada install.
- Mempertahankan rekaman `results/` dan header/lisensi pada source yang dipakai.

Verifikasi perapian: syntax seluruh Python diperiksa, source CMake ditemukan,
dan satu tes instalasi native lulus. Tidak menjalankan ulang MuJoCo atau suite
legacy karena implementasi runtime tidak berubah. Colcon belum mendaftarkan
suite Python ini secara otomatis; gunakan command eksplisit di atas.
