# Panduan pengguna

[Kembali ke README](../README.md)

## Alur kerja keyframe

Studio membuat satu pose awal ketika editor dibuka. Penggeser mengubah pratinjau. **Tambah** menyimpan pose saat ini sebagai frame baru. **Perbarui** menimpa sudut pada baris yang dipilih. Jika langsung memilih baris lain tanpa menyimpan, perubahan slider belum masuk ke timeline.

| Kontrol | Perilaku |
|---|---|
| Pose awal / Nol | Memuat pose bawaan / nilai nol yang dibatasi rentang sendi |
| Cermin kanan ke kiri | Menyalin sendi sisi kanan dengan perubahan tanda sesuai profil demo |
| Naik / Turun | Memindahkan satu baris dalam urutan playback |
| Kembali ke awal | Mengembalikan pose awal setelah pemutaran selesai |
| Fisika | Menggerakkan model demo melalui aktuator MuJoCo dan gravitasi |
| Tahan torso | Mengunci posisi dan orientasi basis selama simulasi untuk mengisolasi gerak sendi |

Klik dua kali nama atau durasi untuk mengedit. Durasi adalah waktu menuju pose tersebut dalam detik. Untuk menahan pose, tambahkan dua pose identik berurutan. Gunakan **Ekspor Lua** sebelum menutup jendela. Tidak ada penyimpanan otomatis.

## Kamera

Seret dengan tombol kiri untuk mengorbit, tombol kanan untuk menggeser dan roda tetikus untuk zoom. **Arena** memperlihatkan area latihan. **Lapangan** memberi tampilan atas. **Reset kamera** mengembalikan sudut pandang.

Pada humanoid demo, **POV robot** menampilkan kamera kepala di kanan atas, kiri atas, atau seluruh area pratinjau. Kamera ini adalah kamera virtual. Gunakan mode inset jika ingin mengatur kamera luar bersamaan.

## URDF kustom

1. Siapkan URDF hasil ekspor beserta seluruh direktori mesh. Konversi Xacro ke URDF dahulu.
2. Klik **Buka URDF…**. Editor baru memiliki timeline sendiri. Profil ini menawarkan **Robot saja** dan **Rock Climbing**.
3. Periksa label setiap sendi. Nomor di sebelah kiri mengikuti urutan kanal di editor. Nomor ini tidak menetapkan ID servo pada bus fisik.
4. Coba gerakkan satu sendi dan simpan pose pertama. Gunakan **Ekspor Lua** untuk membuat berkas dengan daftar kanal profil.

Editor membaca joint revolute serta continuous. Batas revolute berasal dari URDF dalam radian dan ditampilkan dalam derajat. Continuous memakai rentang editor ±180°. Pose awal memakai nol atau batas terdekat. Joint fixed dan sendi dengan batas tetap dilewati. Joint mimic mengikuti induknya.

Jika file berisi deklarasi transmission atau ros2_control dengan command_interface, hanya sendi yang dideklarasikan yang dijadikan kontrol independen. Jika tidak ada deklarasi, sendi pasif yang tidak ditandai dapat ikut muncul. Prismatic, floating dan planar belum didukung.

Referensi mesh dapat berupa path relatif, file://, atau package:// pada paket lokal. Untuk berbagi, pertahankan struktur direktori dan gunakan path relatif. Model kecil di [examples/mini.urdf](../examples/mini.urdf) memakai bentuk primitif sehingga dapat dibuka langsung.

## Vision Basket opsional

Gunakan lingkungan terpisah bila perlu. Pasang dependensi inti, lalu jalankan `python -m pip install ultralytics`. Letakkan bobot deteksi Basketball tepercaya milik sendiri di `weights/basketball_v8n.pt` atau `weights/best.pt`, lalu mulai ulang aplikasi. Tombol dinonaktifkan bila file tidak ada. Label yang digunakan panel meliputi `ball`, `rim` dan `backboard`. Mode **Bantu warna** menambahkan heuristik warna dan bentuk pada hasil deteksi. Label CV menunjukkan kandidat dari heuristik.

## Pemecahan masalah

| Gejala | Pemeriksaan |
|---|---|
| Qt gagal setelah memakai PyQt5 dari pip | Buat lingkungan baru dengan Python sistem dan opsi --system-site-packages sesuai README. Gunakan paket python3-pyqt5 dari apt. |
| Qt gagal memuat xcb | Jalankan pada sesi desktop lokal. Pastikan paket sistem di README terpasang dan terminal memiliki akses ke display. |
| Tampilan OpenGL kosong | Periksa driver grafis. Coba `LIBGL_ALWAYS_SOFTWARE=1 bash run_studio.sh` jika Mesa tersedia. |
| ModuleNotFoundError | Pastikan perintah instalasi menggunakan Python dari .venv. |
| Mesh tidak ditemukan | Periksa struktur paket, ekstensi dan besar kecil huruf nama file. |
| Gerakan berubah saat Fisika aktif | Bandingkan dahulu dalam mode kinematik. Gravitasi, kontak dan keterbatasan aktuator memengaruhi hasil dinamik. |
| Impor ditolak | Periksa model aktif dan daftar kanal. Profil kustom membutuhkan komentar BFC-URDF yang dihasilkan editor. |
