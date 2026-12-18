# Cognitive Robotic Arm – Development Repository

Source runtime Planning telah dihubungkan ke node C++; RViz memakai node Python terpisah.
Build native dan dua uji ROS–Motion–MuJoCo headless berhasil; kamera dan parity penuh belum diuji. Struktur program dan urutan verifikasi ada di [Arsitektur Planning](src/planning/ARCHITECTURE.md).


Binding default Planning dibatasi untuk viewer dan harness native. Binding callback lama berada di `src/planning/test/legacy_bindings/` dan tidak ikut build default; rincian pemilihan build tes ada di dokumen arsitektur.
