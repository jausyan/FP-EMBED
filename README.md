# Self-Balancing Robot

**Final Project Praktikum Sistem Tertanam**  
**Kelompok:** 23

| No. | Nama lengkap | NRP |
| --- | --- | --- |
| 1 | Mohammad Khirz El Jausyan | 5024241009 |
| 2 | Verdia Nachel Tunggal Dewi | 5024241012 |
| 3 | Alfin Hadi Komarudin | 5024241069 |

## Latar Belakang dan Tujuan

Self-balancing robot merupakan robot beroda dua yang bekerja berdasarkan prinsip *inverted pendulum*. Posisi tegaknya tidak stabil secara alami sehingga diperlukan sistem kendali yang terus menerus mengoreksi kemiringan badan melalui gerakan roda. Proyek ini bertujuan merancang robot yang mampu mempertahankan keseimbangan secara otomatis dan bergerak melalui lintasan dengan perintah pengguna dari GUI pada ponsel. Sensor IMU dan encoder digunakan sebagai umpan balik untuk mengendalikan sudut, kecepatan, dan arah robot. Target pengujian adalah berdiri pada titik awal dan mencapai checkpoint 1 hingga checkpoint 3 tanpa jatuh. 

## Spesifikasi Hardware dan Bill of Materials (BOM)

| No. | Komponen | Spesifikasi rancangan | Jumlah | Biaya aktual (Rp) |
| --- | --- | --- | ---: | ---: |
| 1 | Mikrokontroler | ESP32-WROOM-32 DevKit | 1 | [ISI DATA] |
| 2 | IMU | GY-521 MPU6050 | 1 | [ISI DATA] |
| 3 | Motor DC | JGA25-370 12 V dengan Hall encoder | 2 | [ISI DATA] |
| 4 | Roda | Diameter 65 mm | 2 | [ISI DATA] |
| 5 | Motor driver | L298N dual H-bridge | 1 | [ISI DATA] |
| 6 | Baterai | LiPo 2S 7,4 V, minimal 1000 mAh | 1 | [ISI DATA] |
| 7 | Regulator | MP1584EN, keluaran 5 V | 1 | [ISI DATA] |
| 8 | Sakelar | Minimal 2 A | 1 | [ISI DATA] |
| 9 | Kapasitor | 470 µF/16 V dan 100 nF | 2 | [ISI DATA] |
| 10 | Resistor | 10 kΩ pull-down | 4 | [ISI DATA] |
| 11 | Pembagi tegangan (opsional) | 20 kΩ dan 10 kΩ | 2 | [ISI DATA] |
| 12 | Sasis dan pengikat | Cetak 3D tiga tingkat, baut M3 | 1 set | [ISI DATA] |
| 13 | Perfboard dan header | Papan rangkaian | 1 set | [ISI DATA] |
| 14 | Kabel dan konektor | AWG 22–24, konektor baterai | 1 set | [ISI DATA] |
| | **Total biaya riil** | | | **[ISI DATA]** |

Rancangan sasis memiliki dimensi 193 × 65 × 150 mm. Desain mekanis tersedia pada [CHASSIS.md](CHASSIS.md) dan [folder CAD](cad/).

## Arsitektur Sistem dan Wiring Diagram

### Blok diagram sistem

```mermaid
flowchart TD
    GUI[GUI ponsel] -->|WiFi: perintah kecepatan dan arah| ESP[ESP32]
    IMU[MPU6050] -->|Akselerometer dan giroskop| ESP
    ENC[Encoder kiri dan kanan] -->|Pulsa kuadratur| ESP
    ESP --> FILTER[Estimasi sudut dan kecepatan]
    FILTER --> CTRL[Kendali sudut PD, kecepatan PI dan yaw PI]
    CTRL -->|PWM| DRIVER[L298N]
    DRIVER --> MOTOR[Motor DC kiri dan kanan]
    MOTOR --> ENC
    MOTOR --> BODY[Gerakan badan robot]
    BODY --> IMU
    ESP -->|Telemetri| GUI
```

ESP32 mengolah umpan balik sensor dan menghasilkan sinyal PWM untuk kedua motor. GUI memberikan perintah gerak, sedangkan keseimbangan ditangani secara otomatis oleh firmware.

### Wiring diagram

![Wiring diagram robot](wiring_scheme.svg)

### Tabel pinout ESP32

| Pin ESP32 | Sambungan | Fungsi |
| --- | --- | --- |
| GPIO21 | MPU6050 SDA | Data I2C |
| GPIO22 | MPU6050 SCL | Clock I2C |
| GPIO25 | L298N IN1 | PWM motor kiri maju |
| GPIO26 | L298N IN2 | PWM motor kiri mundur |
| GPIO27 | L298N IN3 | PWM motor kanan maju |
| GPIO33 | L298N IN4 | PWM motor kanan mundur |
| GPIO34 | Encoder kiri A | Pulsa encoder |
| GPIO35 | Encoder kiri B | Pulsa encoder |
| GPIO36 | Encoder kanan A | Pulsa encoder |
| GPIO39 | Encoder kanan B | Pulsa encoder |
| GPIO32 | Pembagi tegangan baterai (opsional) | ADC |
| GPIO2 | LED onboard | Indikator status |
| 3V3 | IMU VCC dan suplai encoder | Daya sensor |
| VIN | Keluaran regulator 5 V | Daya ESP32 |
| GND | Ground seluruh komponen | Referensi bersama |

| Pin konektor JGA25 | Sambungan |
| --- | --- |
| 1 | OUT1 (kiri) / OUT3 (kanan) |
| 2 | GND |
| 3 | Encoder A |
| 4 | Encoder B |
| 5 | 3,3 V encoder |
| 6 | OUT2 (kiri) / OUT4 (kanan) |

ENA dan ENB menggunakan jumper. Keempat input driver menggunakan resistor pull-down 10 kΩ.

### Power management

```mermaid
flowchart TD
    B[Baterai 2S 7.4 V] --> S[Sakelar]
    S --> D[L298N]
    D --> M[Motor kiri dan kanan]
    S --> R[MP1584EN 5 V]
    R --> E[ESP32 VIN]
    E -->|3.3 V| I[MPU6050 dan encoder]
```

Jalur daya motor dan logika dipisahkan melalui regulator, tetapi seluruh ground disatukan. Kapasitor dipasang paralel pada suplai driver untuk membantu meredam gangguan tegangan. Keluaran regulator perlu diperiksa sebelum ESP32 disambungkan.

## Implementasi Metode (Inti Teknis)

### Data akuisisi dan filtering

MPU6050 membaca percepatan dan kecepatan sudut badan robot. Akselerometer memberikan referensi kemiringan terhadap gravitasi, sedangkan giroskop memberikan informasi perubahan sudut. Kalman Filter menggabungkan keduanya sekaligus memperkirakan bias giroskop. Pembacaan akselerometer yang terganggu oleh percepatan gerak dikoreksi menggunakan informasi encoder, dan bobot pengukurannya dikurangi ketika magnitudo percepatan menyimpang dari gravitasi.

Kecepatan roda dihitung dari perubahan hitungan encoder. Karena encoder mengukur putaran relatif terhadap badan robot, kecepatan translasi dikoreksi dengan laju pitch:

$$
v=r(\dot{\psi}+\omega)
$$

| Tahap | Parameter rancangan |
| --- | --- |
| Frekuensi loop kendali | 200 Hz (5 ms) |
| Low-pass MPU6050 | 42 Hz |
| Low-pass giroskop untuk derivatif | 40 Hz |
| Low-pass kecepatan encoder | 8 Hz |
| PWM motor | 20 kHz |

### Sistem kontrol

Pengendali menggunakan tiga loop yang saling berkaitan. Loop kecepatan PI menghasilkan referensi kemiringan, loop sudut PD menjaga keseimbangan, dan loop yaw PI mengatur arah. Ketika tidak ada perintah belok, informasi heading encoder digunakan untuk membantu menjaga arah.

Persamaan loop sudut sesuai konvensi tanda rancangan:

$$
u_{bal}=K_p(\theta-\theta_{ref})+K_d\omega
$$

Referensi kemiringan diperoleh dari loop kecepatan:

$$
\theta_{ref}=K_{vp}(v_{ref}-v)+K_{vi}\int(v_{ref}-v)\,dt
$$

Keluaran kendali kedua motor dibedakan oleh perintah belok dan kompensasi back-EMF. Firmware juga dirancang dengan pembatas perubahan setpoint, anti-windup, serta kompensasi deadzone motor.

### Tuning dan parameter kendali

Rancangan tuning menggunakan model simulasi pendulum beroda, motor, IMU dan encoder. Nilai awal diperoleh dari pendekatan LQR, kemudian disesuaikan dengan optimasi Nelder–Mead pada beberapa variasi model. Parameter berikut merupakan hasil tuning simulasi yang didokumentasikan pada FINAL-PLAN.md, bukan hasil tuning fisik yang telah dikonfirmasi.

| Parameter | Nilai simulasi | Nilai akhir hardware |
| --- | ---: | --- |
| Kp sudut | 9,25 | [ISI DATA] |
| Ki sudut | 0 (loop PD) | [ISI DATA] |
| Kd sudut | 0,22 | [ISI DATA] |
| Kp kecepatan | 0,34 | [ISI DATA] |
| Ki kecepatan | 0,084 | [ISI DATA] |
| Kp yaw | 0,25 | [ISI DATA] |
| Ki yaw | 0,63 | [ISI DATA] |
| Kompensasi back-EMF | 0,097 | [ISI DATA] |
| Trim sudut | Belum dikonfirmasi | [ISI DATA] |

Setpoint keseimbangan nominal adalah posisi tegak (0° terhadap vertikal), dengan koreksi trim dan referensi dinamis dari loop kecepatan. Setpoint/trim aktual hasil kalibrasi: [ISI DATA].

Tuning fisik direncanakan melalui pengujian arah motor, encoder dan deadzone, kemudian penyesuaian gain sudut, trim, kecepatan dan yaw. Catatan perubahan parameter selama pengujian: [ISI DATA].

### GUI controller

GUI berbasis web memungkinkan pengguna mengendalikan kecepatan dan arah melalui ponsel serta menyesuaikan parameter kendali. Komunikasi menggunakan WiFi dan WebSocket. Tugas kendali dan komunikasi dipisahkan pada dua core ESP32 agar komunikasi tidak mengganggu periode kendali.

Referensi implementasi: [src/](src/), [GUI/](GUI/), [test/](test/) dan [platformio.ini](platformio.ini).

## Hasil Pengujian dan Data Eksperimen

### Hasil simulasi

Berikut ringkasan hasil simulasi yang dilaporkan pada FINAL-PLAN.md. Angka ini bukan pengukuran robot fisik dan simulasi tidak dijalankan ulang dalam penyusunan laporan ini.

| Metrik | Hasil simulasi |
| --- | --- |
| Galat sudut RMS | Sekitar 1° |
| Galat sudut puncak saat perubahan kecepatan | 5° |
| Galat pelacakan kecepatan RMS | 0,09 m/s |
| Galat estimasi sudut RMS tanpa koreksi percepatan encoder | 0,60° |
| Galat estimasi sudut RMS dengan koreksi percepatan encoder | 0,11° |

Hasil tersebut menunjukkan potensi manfaat koreksi percepatan berbasis encoder dalam model simulasi. Validasi pada perangkat fisik tetap diperlukan.

### Grafik Serial Plotter

**Perbandingan sudut raw dan filtered**

[ISI DATA: masukkan gambar Serial Plotter yang memperlihatkan kedua sinyal pada interval waktu yang sama.]

<!-- Setelah gambar tersedia: ![Sudut raw dan filtered](assets/raw_filtered.png) -->

**Respons osilasi saat menjaga keseimbangan**

[ISI DATA: masukkan grafik sudut terhadap waktu saat robot berdiri dan menerima gangguan.]

<!-- Setelah gambar tersedia: ![Respons keseimbangan](assets/balance_response.png) -->

Analisis grafik: [ISI DATA: jelaskan perbedaan noise, amplitudo osilasi, galat sudut dan waktu pemulihan berdasarkan grafik aktual.]

### Pengujian performa lintasan

| No. | Skenario Pengujian | Hasil | Catatan |
|---|---|---|---|
| 1 | Berdiri tanpa bantuan | Berhasil | [Isi catatan] |
| 2 | Mempertahankan keseimbangan saat diam | Stabil | [Isi catatan] |
| 3 | Bergerak maju | Stabil | [Isi catatan] |
| 4 | Bergerak mundur | Stabil | [Isi catatan] |
| 5 | Mempertahankan keseimbangan saat bergerak | Stabil| [Isi catatan] |

Kecepatan rata-rata dihitung menggunakan $v=s/t$. Tambahkan baris sesuai jumlah percobaan sebenarnya. Status berhasil ditentukan berdasarkan target lintasan yang ditetapkan sebelum pengujian.

## Analisis Kendala dan Evaluasi

Tabel berikut memuat potensi kendala dan strategi penanganan yang tercantum atau diturunkan dari rancangan. Kejadian aktual serta efektivitas solusi harus dikonfirmasi melalui pengujian.

| Kendala potensial | Dampak | Strategi penanganan |
| --- | --- | --- |
| Deadzone motor | Motor tidak merespons PWM kecil | Kalibrasi deadzone dan kompensasi bertahap |
| Getaran mekanis pada IMU | Pembacaan sudut tidak stabil | Low-pass filter dan Kalman Filter |
| Percepatan translasi | Estimasi sudut akselerometer menyimpang | Koreksi percepatan menggunakan encoder |
| Penurunan tegangan baterai dan rugi tegangan driver | Torsi motor berkurang | Pemantauan tegangan dan kompensasi suplai bila sensor tersedia |
| Perubahan distribusi massa | Respons kendali berbeda dari simulasi | Evaluasi pemasangan komponen dan tuning ulang |
| Osilasi atau drift | Robot sulit mempertahankan posisi | Penyesuaian gain dan trim berdasarkan respons aktual |

Kendala yang benar-benar terjadi: [ISI DATA]. Solusi yang telah diterapkan dan hasil evaluasinya: [ISI DATA].

## Kesimpulan dan Video Demonstrasi

- Rancangan self-balancing robot memanfaatkan ESP32, IMU, encoder, dan kendali motor sebagai sistem umpan balik untuk mempertahankan posisi tegak.
- Kalman Filter dan koreksi berbasis encoder digunakan untuk meningkatkan kualitas estimasi sudut. Kendali bertingkat memungkinkan pengaturan keseimbangan, kecepatan, dan arah.
- Simulasi yang terdokumentasi memberikan parameter awal untuk tuning. Keberhasilan pada perangkat fisik belum dapat disimpulkan dari data yang tersedia.
- Hasil akhir pengujian: jarak maksimum [ISI DATA] m, kecepatan [ISI DATA] m/s, checkpoint tertinggi [ISI DATA], dan status keseimbangan [ISI DATA].

**Video demonstrasi:** [ISI DATA: URL video robot saat uji coba]
