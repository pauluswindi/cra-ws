# Human sintetis — hasil 12 Desember 2026

Planning C++ → Motion C++ → MuJoCo headless, domain ROS 229 localhost.
Kamera dan robot fisik tidak dijalankan.

```text
+3.937 s  Human capsule dimasukkan dekat goal
+4.134 s  Motion STOPPED; Planning HUMAN_TOO_CLOSE
          Nol EXECUTE selama kapsul masih dekat
+7.943 s  Kapsul dijauhkan
+8.735 s  Motion EXECUTING kembali; GNG_ASTAR
+9.673 s  Motion COMPLETED; error joint maksimum 0.01960 rad
```

Planning menunggu dengan HUMAN_RETREAT_BLOCKED selama kapsul dekat, lalu
menggunakan graf kembali setelah kapsul dijauhkan. Respons status STOPPED
sekitar 0.197 detik diukur dari publikasi kapsul sampai status diterima probe;
ini bukan waktu berhenti mekanis tersertifikasi.

Kapsul muncul mendadak beririsan dengan robot (clearance negatif). Ini menguji
guard terlalu dekat dan pemulihan, belum pencegahan tabrakan atau jalan memutar
RRT. Goal ikut tertutup sehingga alternatif aman tidak diwajibkan tersedia.
STOP awal +3.137 detik terjadi sebelum human masuk: PATH_COLLISION saat target
simulator berubah, bukan respons human. Penyebab detail memerlukan probe lain.

Berikutnya: penghalang di tengah jalur dengan start/goal tetap valid, lalu
uji alternatif tanpa memindahkan human. Jangan memakai hasil ini sebagai
validasi kamera, performa GNG asli, atau parity seluruh runtime.

Probe: `test/verify_native_runtime_simulation.py --human`, memakai environment
container ROS dan package msgs/cra/planning/simulation/motion, dengan
`ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1`. JSON dan log proses ada di folder ini;
run ulang mengganti hasil sebelumnya.
