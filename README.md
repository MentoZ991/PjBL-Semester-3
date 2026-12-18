# Inverted Pendulum Cascade PID Controller (ESP32)

![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32-orange?logo=platformio)
![Framework](https://img.shields.io/badge/Framework-Arduino-00979D?logo=arduino)
![Control](https://img.shields.io/badge/Control-Cascade%20PID%20200Hz-blue)
![Web Serial](https://img.shields.io/badge/Dashboard-Web%20Digital%20Twin-16a34a)

Sistem kendali **Cascade PID** berbasis mikrokontroler **ESP32-WROOM-32** untuk menstabilkan *Inverted Pendulum* secara *real-time* (200 Hz) lengkap dengan **Web Digital Twin** berbasis Web Serial API, perekaman telemetri CSV, antarmuka OLED SSD1306 (berjalan di Core 0), dan proteksi batas ujung rel.

## 1. Website Real-Time Digital Twin (Live Dashboard)

[![Buka Web Digital Twin Live](https://img.shields.io/badge/%F0%9F%9A%80%20BUKA%20WEB%20DIGITAL%20TWIN%20LIVE-Klik%20Disini%20(Chrome%2FEdge)-16a34a?style=for-the-badge)](web/index.html)

*(Aktifkan **Settings → Pages → Branch: main** di GitHub, lalu ganti tautan tombol di atas ke `https://<username>.github.io/<nama-repo>/web/` agar dashboard langsung terbuka secara interaktif lewat 1 klik dari halaman ini.)*

![Pratinjau Web Digital Twin Real-Time](docs/images/web_digital_twin_preview.png)

**Fitur Web Digital Twin (`web/index.html`):**
- Koneksi langsung ke ESP32 via **Web Serial API** (`115200 baud`) tanpa install aplikasi tambahan.
- Animasi 2D *real-time* posisi kereta, batas aman rel, dan sudut batang pendulum.
- Grafik bergulir *real-time* (sudut aktual, target sudut, dan posisi kereta).
- Kontrol tuning `KP_ANG`, `KI_ANG`, `KD_ANG`, `KP_POS`, `KD_POS`, `PWM_MIN`, serta perekaman & **Export CSV**.

---

## 2. Diagram Blok Sistem

![Diagram Blok Cascade PID](docs/images/block_diagram.png)

```mermaid
flowchart LR
    RefPos["Ref Posisi<br/>(0.0 mm)"] --> SumPos((Σ))
    SumPos --> OuterPID["PID Posisi (Outer Loop)<br/>Kp=0.0075, Ki=0.0020, Kd=0.0100"]
    OuterPID -->|"θ_ref = 180° ± Δθ (Clamp ±6°)"| SumAng((Σ))
    SumAng --> InnerPID["PID Sudut (Inner Loop)<br/>Kp=60.0, Ki=0.0, Kd=4.3"]
    InnerPID --> Comp["Kompensasi Dead-band (~104)<br/>& Soft Bumper"]
    Comp -->|"PWM 10-bit @ 20 kHz"| Driver["Driver BTS7960<br/>+ Motor DC & Sabuk"]
    Driver --> Plant["Plant Inverted Pendulum<br/>(Rel 250 mm)"]
    Plant -->|"Sudut θ, ω"| Pot["Potensiometer<br/>(GPIO 34 ADC 12-bit + LPF)"]
    Pot -->|"(-)"| SumAng
    Plant -->|"Posisi x, v"| Enc["Rotary Encoder<br/>(GPIO 25/26 Hardware PCNT)"]
    Enc -->|"(-)"| SumPos
    Plant -.->|"UART 115200 baud ($TEL/$EVT)"| Web["Web Digital Twin<br/>& CSV Logger"]
```

---

## 3. Data & Grafik Hasil Pengujian

Seluruh data di bawah ini diperoleh dari pengujian langsung secara *real-time* pada alat fisik melalui komunikasi serial ESP32 (`115200 baud`) ke **Web Digital Twin**, lalu diekspor ke CSV dan dianalisis.

### A. Identifikasi Respons *Step* Motor — *Open-Loop* (Skrip M1)
Pengujian dilakukan pada 6 episode (`±300`, `±450`, `±600` PWM 10-bit) dengan total **1.413 sampel**.

![Grafik Identifikasi Motor](docs/images/motor_step_identification.png)

| Set | PWM (10-bit) | Durasi Aktif (ms) | Kecepatan Tunak $v_{ss}$ (mm/s) | Gain $K_v$ (mm/s/PWM) | Konstanta Waktu $\tau_m$ (s) | $R^2$ Fit |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1** | +300 | 494 | +105,31 ± 2,63 | 0,3510 | 0,0831 | 0,9930 |
| **2** | -300 | 496 | -97,77 ± 1,02 | 0,3259 | 0,0709 | 0,9901 |
| **3** | +450 | 493 | +183,14 ± 2,00 | 0,4070 | 0,0791 | 0,9910 |
| **4** | -450 | 496 | -180,96 ± 1,71 | 0,4021 | 0,0693 | 0,9941 |
| **5** | +600 | 380 | +258,03 ± 4,26 | 0,4300 | 0,0880 | 0,9957 |
| **6** | -600 | 496 | -257,67 ± 2,86 | 0,4295 | 0,0965 | 0,9972 |
| **Rata-rata** | **±300 s.d. ±600** | **475,8** | **Simetris (±x)** | **0,3909 ± 0,0429** | **0,0811 ± 0,0103** | **0,9935** |

- **Regresi Linier ($v_{ss}$ vs PWM):** Slope melalui titik asal $K_v = 0{,}4093\text{ mm/s/PWM}$ dengan **$R^2 = 0{,}9984$**.
- **Estimasi *Dead-band* Efektif:** $\approx \mathbf{104\text{ PWM}}$ (skala 10-bit).

---

### B. Log Tuning & Evaluasi Keseimbangan Sesi `RUN` (`KP`–`KD`)
Perbandingan variasi redaman derivatif `KD_ANG` pada `KP_ANG = 60`.

![Grafik Perbandingan Tuning PID](docs/images/pid_tuning_comparison.png)

| Parameter | Durasi Aktif (s) | Skor Stabil | Sudut Rata-rata (°) | RMS / Std Sudut (°) | Simpangan Maks (°) | Rentang Cart (mm) | RMS Cart (mm) | Rata-rata \|PWM\| | Chatter PWM (Hz) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1: KP=60, KD=4,2** | 61,22 | 87% | 179,85 (-0,15) | 0,65 / 0,63 | +6,34 (awal) | -41,5 s.d. +59,6 | 23,03 | 188,3 | 2,61 |
| **2: KP=60, KD=4,3 (Optimal)** | **33,36\*** | **88%** | **179,95 (-0,05)** | **0,60 / 0,60** | **±1,66** | **-35,9 s.d. +34,1** | **22,63** | **190,0** | **2,76** |
| **3: KP=60, KD=6,0** | 45,40\* | 87% | 179,87 (-0,13) | 0,66 / 0,64 | ±2,42 | -34,1 s.d. +40,2 | 23,20 | 234,8 | 4,49 |

*\*Durasi aktif murni pada sesi `RUN`.*

- **`KP_ANG = 60, KD_ANG = 4,3`** memberikan performa paling optimal: skor stabilitas tertinggi (**88%**), simpangan baku/RMS sudut terkecil (**0,60°**), dan rentang ayunan kereta paling rapat (**-35,9 s.d. +34,1 mm**).
- Menaikkan `KD_ANG` terlalu tinggi ke **`6,0`** memperkuat *noise* pembacaan laju sudut sehingga *chattering* PWM melonjak dari **2,76 Hz** ke **4,49 Hz** dan konsumsi PWM naik ~24%.

---

### C. Evaluasi Indikator Kinerja Alat (Butir 9)

| Indikator Kinerja Alat | Target | Hasil Terukur Alat |
| :--- | :--- | :--- |
| **Keseimbangan berkelanjutan tanpa `FAULT`** | $\ge 60\text{ s}$ | `33,36 s` aktif pada `KD=4,3` *(sempat `61,22 s` pada `KD=4,2` tanpa `FAULT`)* |
| **Simpangan baku sudut ($\theta_{\text{std}}$)** | $< 1^\circ$ | **`0,60°`** (`0,596°`) pada `KP=60, KD=4,3` |
| **Ayunan posisi kereta** | $\le \pm 20\text{ mm}$ *(tanpa hanyut)* | `-35,9` s.d. `+34,1 mm` *(tanpa hanyut ke ujung)* |
| **Pemulihan dorongan batang ($\ge 5^\circ$)** | Pulih dalam $\le 2\text{ s}$ | Belum terekam sentilan $\ge 5^\circ$ di tengah sesi `KD=4,3` |
| **Perbandingan alat vs simulasi (gain sama)** | Frekuensi & amplitudo ayunan | Osilasi `~0,54 Hz`, sudut `±1,66°`, kereta `±35,9 mm` *(selisih akibat gesekan rel/sabuk, dead-band ~104 PWM, dan noise ADC)* |

---

## 4. Pemetaan Pin Perangkat Keras (ESP32)

| Komponen | Pin ESP32 | Keterangan |
| :--- | :--- | :--- |
| **OLED SSD1306 (I2C)** | `GPIO 21` (SDA), `GPIO 22` (SCL) | 400 kHz, dirender pada Core 0 |
| **Potensiometer Sudut** | `GPIO 34` (ADC1_CH6) | 12-bit ADC, `ADC_11db`, 16x *trimmed mean* |
| **Rotary Encoder** | `GPIO 25` (Phase A), `GPIO 26` (Phase B) | Hardware `PCNT` 32-bit, *glitch filter* 10 µs |
| **Driver BTS7960** | `GPIO 18` (RPWM), `GPIO 19` (LPWM), `GPIO 16` (R_EN), `GPIO 17` (L_EN) | PWM 10-bit (`0–1023`) @ `20 kHz` |
| **Tombol HMI** | `GPIO 13` (OK), `GPIO 4` (STOP), `GPIO 27` (UP), `GPIO 23` (DOWN) | `INPUT_PULLUP`, *debounce* 40 ms |
| **LED Status & Jitter Probe** | `GPIO 2` (LED), `GPIO 32` (Jitter 200 Hz) | Indikator state & verifikasi periode 5 ms |
