# Inverted Pendulum Cascade PID (ESP32)

Controller **Cascade PID** berbasis ESP32 dengan PlatformIO untuk sistem *Inverted Pendulum* (driver BTS7960, potensiometer sudut, rotary encoder PCNT hardware, dan layar OLED SSD1306).

## Struktur Proyek
```text
inverted-pendulum-esp32/
├── platformio.ini
├── .gitignore
├── README.md
├── include/
│   ├── config.h        # Pin GPIO & konstanta kontrol
│   ├── types.h         # Enum, struct, dan debounce tombol
│   ├── globals.h       # Deklarasi extern variabel bersama
│   ├── storage.h       # Simpan/muat NVS Flash (Preferences)
│   ├── encoder.h       # Quadrature encoder PCNT hardware ESP32
│   ├── sensors.h       # Pembacaan ADC potensiometer & filter LPF
│   ├── motor.h         # Driver motor BTS7960 10-bit PWM & rem darurat
│   ├── pid_control.h   # Cascade PID, timer 200 Hz, evaluasi sesi RUN
│   ├── ui_oled.h       # Tampilan OLED U8g2, task Core 0, & LED status
│   ├── calibration.h   # Kalibrasi sudut 4 titik & auto mm/count
│   ├── testing.h       # Mode pengujian (STAT, TOG, STEP, DB2, JITTER, LED)
│   └── telemetry.h     # Perintah Serial, Web Digital Twin, & dump CSV
└── src/
    ├── main.cpp
    ├── globals.cpp
    ├── storage.cpp
    ├── encoder.cpp
    ├── sensors.cpp
    ├── motor.cpp
    ├── pid_control.cpp
    ├── ui_oled.cpp
    ├── calibration.cpp
    ├── testing.cpp
    └── telemetry.cpp
```