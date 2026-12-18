# Pengujian Planning

Panduan aktif dan struktur pengujian ada di [test/README.md](../test/README.md).
Alur runtime dan batas verifikasi ada di [ARCHITECTURE.md](../ARCHITECTURE.md).

Build native dan probe dasar ROS → Motion → MuJoCo sudah berhasil. Hasil itu
belum membuktikan seluruh kasus manusia dinamis, kamera, atau parity legacy.
Runtime produksi C++; viewer Python terpisah. Tes pembanding Python berada di
`test/legacy/` dan memakai bridge opsional, bukan backend runtime produksi.
