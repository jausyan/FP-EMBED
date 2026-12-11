# Self-Balancing Robot

**Final Project Praktikum Sistem Tertanam**  
**Kelompok:** 23

| No. | Nama lengkap | NRP |
| --- | --- | --- |
| 1 | Mohammad Khirz El Jausyan | 5024241009 |
| 2 | Verdia Nachel Tunggal Dewi | 5024241012 |
| 3 | Alfin Hadi Komarudin | 5024241069 |

## Latar Belakang dan Tujuan

Self-balancing robot merupakan robot beroda dua yang bekerja berdasarkan prinsip *inverted pendulum*. Posisi tegaknya tidak stabil secara alami sehingga diperlukan sistem kendali yang terus menerus mengoreksi kemiringan badan melalui gerakan roda. Proyek ini bertujuan merancang robot yang mampu mempertahankan keseimbangan secara otomatis dan bergerak melalui lintasan dengan perintah pengguna dari GUI pada ponsel. Sensor IMU dan encoder yang digunakan sebagai umpan balik untuk mengendalikan sudut, kecepatan, dan arah robot. Target pengujian adalah berdiri pada titik awal dan mencapai checkpoint 1 hingga checkpoint 3 tanpa jatuh. 

## Spesifikasi Hardware dan Bill of Materials (BOM)

| No. | Komponen | Spesifikasi rancangan | Jumlah | Biaya aktual (Rp) |
| --- | --- | --- | ---: | ---: |
| 1 | Mikrokontroler | ESP32-WROOM-32 DevKit | 1 | 65.000 |
| 2 | IMU | GY-521 MPU6050 | 1 | 23.000 |
| 3 | Motor DC | JGA25-370 12 V dengan Hall encoder | 2 | 220.000 |
| 4 | Roda | Diameter 65 mm | 2 | 10.000 |
| 5 | Motor driver | L298N dual H-bridge | 1 | 10.000 |
| 6 | Baterai | LiPo 2S 7,4 V, minimal 1000 mAh | 4 | 38.000 |
| 7 | Regulator | MP1584EN, keluaran 5 V | 1 | 13.000 |
| 8 | Sakelar | Minimal 2 A | 1 | 13.000 |
| 9 | Kapasitor | 470 µF/16 V dan 100 nF | 2 | 3.000 |
| 10 | Resistor | 10 kΩ pull-down | 4 | 2.000 |
| 11 | Sasis dan pengikat | Cetak 3D tiga tingkat, baut M3 | 1 set | 45.000 |
| 12 | Perfboard dan header | Papan rangkaian | 1 set | 3.000 |
| 13 | Kabel dan konektor | AWG 22–24, konektor baterai | 1 set | 20.000 |
| 14 | Holder Baterai | holder baterai 3 sell | 1 | 8.000 | 
| | **Total biaya riil** | | | **473.000** |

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

Rancangan tuning menggunakan model simulasi pendulum beroda,
motor, IMU, dan encoder. Nilai awal diperoleh dari pendekatan
LQR, kemudian disesuaikan dengan optimasi Nelder–Mead.
Parameter kendali selanjutnya disesuaikan melalui fitur
live PID tuning pada GUI controller.

| Parameter | Nilai Simulasi | Nilai Akhir Hardware |
|---|---:|---:|
| Kp sudut | 9,25 | 4,0000 |
| Ki sudut | 0 | 0,0000 |
| Kd sudut | 0,22 | 0,1350 |
| Kp kecepatan | 0,34 | 0,5108 |
| Ki kecepatan | 0,084 | 0,0553 |
| Kp yaw | 0,25 | 0,0918 |
| Ki yaw | 0,63 | 1,9470 |
| Kompensasi back-EMF | 0,097 | 0,0450 |
| Trim sudut | Belum dikonfirmasi | 0,0000 |

Setpoint keseimbangan nominal ditetapkan pada posisi tegak
(0° terhadap vertikal) dengan nilai trim sebesar 0.

Penyesuaian parameter kendali dilakukan melalui GUI controller
secara real-time. Terdapat perbedaan antara nilai parameter
hasil simulasi dan konfigurasi pada hardware. Penyesuaian ini
bertujuan untuk memperoleh respons kendali yang sesuai dengan
karakteristik fisik robot serta mengurangi osilasi saat robot
mempertahankan keseimbangan.

### GUI controller

GUI berbasis web memungkinkan pengguna mengendalikan kecepatan dan arah melalui ponsel serta menyesuaikan parameter kendali. Komunikasi menggunakan WiFi dan WebSocket. Tugas kendali dan komunikasi dipisahkan pada dua core ESP32 agar komunikasi tidak mengganggu periode kendali.

Referensi implementasi: [src/](src/), [GUI/](GUI/), [test/](test/) dan [platformio.ini](platformio.ini).

## Hasil Pengujian dan Data Eksperimen

Gambar berikut membandingkan respons model simulasi sebelum dan sesudah penyesuaian PID. Sebelum tuning, grafik memperlihatkan respons terhadap perubahan setpoint kecepatan yang lebih sederhana. Setelah tuning, model diuji dengan beberapa perubahan setpoint yang lebih beragam; kurva sudut dan kecepatan mengikuti referensi pada sebagian besar respons, meskipun masih tampak overshoot saat perubahan cepat. Pada sesi yang ditampilkan, GUI melaporkan biaya optimasi turun dari 79,63 menjadi 7,09. Nilai tersebut merupakan hasil optimasi simulasi pada sesi itu, bukan pengukuran kinerja robot fisik.

<p align="center">
  <img src="assets/before-tuning.png" alt="Grafik respons simulasi robot sebelum tuning PID" width="49%">
  <img src="assets/after-tuning.png" alt="Grafik respons simulasi robot sesudah tuning PID" width="49%">
</p>
<p align="center"><em>Sebelum tuning (kiri) dan sesudah tuning (kanan); kedua gambar berasal dari GUI simulasi.</em></p>


### Pengujian performa lintasan

Pada simulasi PID tuning, robot menyelesaikan uji standar selama sekitar 22 detik tanpa terjatuh. Skenario mencakup perintah kecepatan +0,3 m/s, lalu −0,2 m/s, gangguan dorong, dan perintah belok; hasilnya mencatat galat sudut RMS 1,24°, galat sudut maksimum 5,43°, serta galat kecepatan RMS 0,074 m/s. Pada robustness sweep, robot juga tetap berdiri pada sembilan variasi model, termasuk perubahan massa, tegangan baterai, getaran, gesekan, keterlambatan aktuator, bias giroskop, dan tinggi pusat massa. Ini merupakan hasil simulasi, bukan hasil uji lintasan fisik; data kecepatan rata-rata fisik ($v=s/t$), jarak tempuh, dan catatan keberhasilan maju-mundur masih perlu diperoleh melalui pengujian robot nyata.

## Analisis Kendala dan Evaluasi

Kendala yang dijumpai pada sistem meliputi deadzone motor, getaran mekanis yang dapat mengganggu pembacaan IMU, serta percepatan translasi yang dapat membuat estimasi sudut akselerometer menyimpang. Penanganannya mencakup kalibrasi deadzone dan kompensasi PWM secara bertahap, penggunaan low-pass filter dan Kalman Filter untuk mengurangi noise, serta koreksi estimasi percepatan dengan data encoder. Perubahan distribusi massa juga dapat mengubah respons robot dari simulasi, sehingga pemasangan komponen dan parameter kendali perlu dievaluasi kembali. Osilasi atau drift ditangani dengan menyesuaikan gain dan trim berdasarkan respons robot saat pengujian.

Tegangan baterai berpengaruh langsung pada tegangan yang tersedia untuk motor. Saat motor meminta arus besar, terutama ketika robot melakukan perubahan gerak mendadak, tegangan baterai dapat turun (voltage sag). Baterai yang digunakan tidak mampu memasok arus puncak yang dibutuhkan untuk gerakan tersebut, dan tidak adanya kapasitor penyangga di dekat driver membuat lonjakan kebutuhan arus tidak dapat disuplai sementara secara lokal. Akibatnya, tegangan motor dan torsi sesaat berkurang, sehingga robot tidak dapat menangani gerakan burst dengan baik. Pemantauan tegangan dan penggunaan baterai serta kapasitor yang sesuai dengan kebutuhan arus driver dapat membantu mengurangi kendala ini.



## Kesimpulan dan Video Demonstrasi

Perbandingan simulasi sebelum dan sesudah tuning menunjukkan perbaikan signifikan dalam respons sistem kontrol. Sebelum tuning, grafik respons menampilkan osilasi yang besar dan tidak terkontrol dengan sudut berfluktuasi di sekitar ±6°; parameter kendali pada fase ini adalah Kp sudut 8,32, Kd 0,285, Kp kecepatan 0,357, Ki kecepatan 0,078, dan kBemf 0,065 menghasilkan biaya optimasi 79,63. Sesudah tuning dengan Nelder–Mead optimization, parameter diperbarui menjadi Kp sudut 8,34, Kd 0,320, Kp kecepatan 0,380, Ki kecepatan 0,053, dan kBemf 0,102 dengan biaya optimasi menurun drastis menjadi 7,09. Grafik sesudah tuning menunjukkan empat perbaikan utama: (1) tracking sudut lebih baik dengan kurva sudut (tilt) mengikuti referensi dengan osilasi minimal pada rentang ±3° dibanding ±6° sebelumnya, (2) respons kecepatan lebih halus dengan tracking terhadap setpoint lebih cepat dan responsif tanpa overshoot berlebih menunjukkan keseimbangan baik antara kp dan ki loop kecepatan, (3) stabilitas motor meningkat dengan kurva kontrol motor (PWM command) tampak lebih halus dan terstruktur menunjukkan penghilangan perilaku chaotic yang sebelumnya terdapat, dan (4) kontrol heading konsisten dengan loop yaw stabil dalam fase tuning akhir dan osilasi berkurang dibanding fase awal. Proses tuning berbasis simulasi berhasil mengoptimasi parameter kendali untuk meningkatkan performa model matematis robot dengan perbaikan utama berupa penurunan osilasi sebesar ≈50% dan peningkatan akurasi tracking referensi kecepatan dan sudut; namun hasil ini masih terbatas pada domain simulasi dengan asumsi model ideal dan validasi pada robot fisik masih diperlukan untuk memastikan parameter tuning efektif menghadapi ketidakpastian model, nonlinearitas motor, gangguan lingkungan, dan kendala daya baterai (voltage sag saat beban puncak). Rekomendasi untuk pengujian selanjutnya mencakup implementasi parameter tuning ke firmware robot dan pengujian statis (berdiri tegak tanpa gerak), pengujian dinamis dengan perintah referensi bervariasi seperti skenario simulasi, evaluasi terhadap gangguan fisik (dorakan, perubahan masa, kemiringan permukaan) untuk memverifikasi robustness, serta perbaikan daya dengan baterai berkemampuan arus tinggi dan penambahan kapasitor bulk di dekat L298N.   

---
Video demonstrasi robot dapat diakses di [Video Demo Self Balancing Robot](https://drive.google.com/file/d/1T7HtJ2XDVPdSSRqtAHc50zkxyVXnqy6R/view).
