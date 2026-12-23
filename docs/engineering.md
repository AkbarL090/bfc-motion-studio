# Arsitektur dan pengujian

[Kembali ke README](../README.md)

## Dari slider ke gerakan

```mermaid
flowchart LR
    A[Slider dan input angka] --> B[Pose dalam derajat]
    B --> C[Timeline keyframe]
    C <--> D[File Lua]
    C --> E[Interpolasi linear]
    E --> F[Pose kinematik]
    E --> G[Target aktuator demo]
    G --> H[Langkah fisika MuJoCo]
    H --> I[Viewport Qt]
    F --> I
    I --> J[Kamera luar dan POV]
```

| Komponen | Tanggung jawab |
|---|---|
| [motion_studio.py](../studio/motion_studio.py) | Menyimpan keyframe, mengatur waktu playback, serta memetakan sudut dan format Lua |
| [viewer_runner.py](../studio/viewer_runner.py) | Merender MuJoCo dalam QOpenGLWidget, menangani input mouse dan kamera tambahan |
| [urdf_profile.py](../studio/urdf_profile.py) | Memuat mesh dan mendefinisikan kontrol sendi untuk model baru |
| [humanoid.xml](../studio/humanoid.xml) | Humanoid demonstrasi yang dibangun dengan geometri primitif |
| [basketball_vision.py](../studio/basketball_vision.py) | Inferensi opsional di worker terpisah dan overlay hasil |
| [basket_pixels.py](../studio/basket_pixels.py) | Pemeriksaan kandidat berbasis piksel untuk Basketball |

## Keputusan desain

**Satu viewport.** Kamera utama dan kamera kepala memakai model serta state MuJoCo yang sama. Koordinat gambar disesuaikan dengan skala piksel layar. Pengguna bisa mengedit sudut sambil melihat kedua sudut pandang tanpa menumpuk jendela.

**Dua cara playback.** Timeline menyimpan sudut dalam derajat. Untuk fraksi waktu `u` dari 0 hingga 1, nilai transisi adalah `awal + u × (akhir − awal)`. Dalam mode kinematik, program mengatur pose dan memperbarui geometri. Dalam mode fisika, target aktuator disampel pada langkah waktu simulasi. Waktu layar dan langkah integrasi fisika bisa berbeda.

**Kanal dan aktuator.** Pada profil demo, rotasi lutut terkait dengan hip pitch. Dua kontrol lutut bersifat baca saja. Model memiliki 18 aktuator independen, sedangkan format pose memuat 20 nilai. Indeks pada `mot.servos` mengacu pada urutan tabel berikut, dimulai dari 1.

| Posisi data | Kelompok | Label kanal |
|---|---|---|
| 1–2 | Kepala | 19, 20 |
| 3–5 | Lengan kiri | 2, 4, 6 |
| 6–11 | Kaki kiri | 8, 10, 12, 14, 16, 18 |
| 12–17 | Kaki kanan | 7, 9, 11, 13, 15, 17 |
| 18–20 | Lengan kanan | 1, 3, 5 |

Parser mengambil nilai numerik dari subset format Lua tanpa menjalankan skrip. Untuk URDF kustom, urutan nama joint dicatat di komentar BFC-URDF. Kecocokan nama belum menjamin kesamaan dimensi, titik nol, atau batas mekanik.

**Arena latihan.** [Rock Climbing](../studio/climbing_wall.xml) mengacu pada HuroCup Rock Climbing (Pro), versi 0.0.1, 18 Januari 2026, RC-1 dan RC-6.2. Matras 2 × 2 m, dinding 0,90 × 1,80 m, jarak awal 0,50 m, dan 53 pegangan merah. Posisi pegangan merupakan contoh latihan. Studio tidak menilai hasil pertandingan.

## Verifikasi lokal

Jalankan dari root repositori sesudah mengaktifkan lingkungan Python.

```bash
python studio/check_scenes.py
python studio/check_lua_roundtrip.py
python studio/check_urdf.py
python studio/check_climbing.py
python studio/check_pov_qt.py
```

| Uji | Hal yang diperiksa |
|---|---|
| check_scenes | Keempat model berhasil dimuat dan beberapa langkah fisika menghasilkan nilai yang valid |
| check_lua_roundtrip | Empat pose dalam wave.lua dapat diekspor dan dibaca kembali tanpa perubahan nilai |
| check_urdf | Jumlah kanal berbeda, mimic, ekspor, impor, playback dan isolasi timeline |
| check_climbing | Dimensi dinding dan matras, jarak pegangan dan render EGL |
| check_pov_qt | Inset kiri dan kanan, serta perubahan kamera saat kepala bergerak |

Dua uji terakhir memerlukan EGL dan desktop OpenGL secara berurutan. Uji ini tidak mengukur akurasi terhadap robot fisik ataupun tingkat keberhasilan lomba.
