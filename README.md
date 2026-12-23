# BFC Motion Studio

**Editor gerak humanoid berbasis Python, PyQt5, dan MuJoCo.** Susun pose, atur durasi transisi, lalu lihat gerakan melalui kamera luar dan kamera kepala robot dalam satu jendela.

[English overview](docs/EN.md) · [Panduan pengguna](docs/guide.md) · [Arsitektur dan pengujian](docs/engineering.md) · [Unduh ZIP](https://github.com/AkbarL090/bfc-motion-studio/archive/refs/heads/main.zip)

![Motion Studio memutar contoh gerakan tangan dengan kamera kepala di kanan atas dan timeline di bawah](docs/studio.png)

## Mengapa saya membuat Studio

Saat mengembangkan gerakan humanoid bersama Barelang FC di Politeknik Negeri Batam, saya perlu memeriksa perubahan sudut dan durasi sebelum mencoba gerakan pada robot fisik. Ada dua kendala praktis. Jendela simulator sering menutupi editor, dan susunan servo satu robot belum tentu cocok dengan robot lain.

Studio menempatkan simulasi di sebelah kontrol sendi. Timeline menyimpan setiap pose beserta durasinya. Ketika pengguna membuka URDF lain, Studio membuat panel sendi dan timeline tersendiri agar pekerjaan pada model pertama tetap utuh.

**Versi portofolio** menggunakan humanoid demo dari bentuk geometris sederhana. Model dapat dijalankan tanpa CAD internal tim, Jetson, ROS 2, kamera fisik, atau servo. Robot demo memiliki 20 kanal pose dan 18 aktuator simulasi. Dua kanal lutut mengikuti gerakan pinggul.

## Mulai di Ubuntu

Gunakan Python 3.12 dari Ubuntu, PyQt5 dari apt dan desktop dengan OpenGL. Jalankan dari terminal biasa.

```bash
sudo apt update
sudo apt install git python3-venv python3-pyqt5 libgl1 libegl1 libxkbcommon-x11-0 libxcb-xinerama0 libxcb-cursor0
git clone https://github.com/AkbarL090/bfc-motion-studio.git
cd bfc-motion-studio
/usr/bin/python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
bash run_studio.sh
```

Jika memakai ZIP, ekstrak dan buka terminal di folder yang berisi `requirements.txt`. Lanjutkan dari langkah `/usr/bin/python3 -m venv --system-site-packages .venv`. Untuk sesi berikutnya cukup jalankan `bash run_studio.sh`.

### Demo pertama dalam empat pose

1. Matikan **Fisika** agar gerakan mengikuti sudut keyframe secara langsung.
2. Klik **Impor Lua**, pilih [examples/wave.lua](examples/wave.lua), lalu klik **Putar**. Empat pose berlangsung 3,2 detik.
3. Pilih pose **Sapa**. Ubah sudut siku kanan, lalu klik **Perbarui** untuk menyimpan perubahan pada baris tersebut.
4. Klik dua kali durasi pose, ubah dari 0,50 ke 1,00 detik dan putar lagi. Total durasi menjadi 3,7 detik.
5. Pilih **Ekspor Lua** dan simpan dengan nama baru. Buka kembali untuk memeriksa hasilnya.

## Coba robot lain

```bash
bash run_studio.sh --urdf examples/mini.urdf
```

Contoh ini hanya memiliki tiga sendi. Klik **Buka URDF…** untuk mencoba model sendiri. Baca [aturan pemetaan kanal dan mesh](docs/guide.md#urdf-kustom) sebelum membawa motion ke model lain.

![Editor menyesuaikan diri dengan URDF mini tiga kanal](docs/urdf.png)

## Arena latihan

| Mode | Yang dapat diperiksa |
|---|---|
| Robot saja | Pose, urutan keyframe, dan interpolasi |
| Basketball | Kontak simulasi, variasi posisi bola, dan kamera kepala |
| Archery | Orientasi badan 90° dan tampilan arena bergerak |
| Rock Climbing | Jangkauan sendi terhadap dinding dan pegangan |

![Tampilan arena Rock Climbing di editor](docs/climbing.png)

## Cakupan dan batasan

- Model demo mendukung mode kinematik dan simulasi fisika. Profil URDF kustom memakai basis tetap dan mode kinematik.
- Deteksi Basketball bersifat opsional. Bobot model dan dataset tim tidak disertakan.
- Proyek ini fokus pada penyuntingan motion. Kode strategi pertandingan, pelacakan Archery, komunikasi aktuator, dan paket ROS robot berada di luar distribusi publik.
- Gerakan demo belum divalidasi pada perangkat keras. File Lua menyimpan kanal profil editor. ID, arah servo, titik nol, dan batas mekanis harus diverifikasi secara terpisah.

## Tentang proyek

**Muhammad Akbar Iqvi** · [@AkbarL090](https://github.com/AkbarL090) · Barelang FC, Politeknik Negeri Batam

Fokus rekayasa saya meliputi integrasi MuJoCo ke GUI, manajemen keyframe, pertukaran data Lua, serta adaptasi editor untuk model URDF berbeda. Lihat [catatan implementasi dan cara menjalankan pengujian](docs/engineering.md). Untuk melaporkan masalah, sertakan versi Python, sistem operasi, langkah reproduksi, dan pesan error di [Issues](https://github.com/AkbarL090/bfc-motion-studio/issues). Hindari mengunggah model atau data internal tim.
