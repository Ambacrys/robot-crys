# robot-crys

Repositori monorepo proyek robotika (`hardware`, `firmware`, `ros2_ws`, `docker`, `docs`, dan `.github/workflows`).
## Struktur Direktory

```text
robot-crys/
├── .github/
│   └── workflows/
│       └── ci.yml                 # definisi pipeline CI/CD (GitHub Actions)
├── docker/                        # lingkungan build yang reproducible
├── docs/                          # arsitektur, ADR, panduan
│   └── arsitektur-dan-pid.md      # dokumentasi arsitektur & PID
├── firmware/                      # low level: STM32/ESP32 (PlatformIO/CMake)
├── hardware/                      # skematik KiCad, BOM, tautan CAD
├── ros2_ws/
│   └── src/
│       ├── robot_control/         # ros2_control, hardware interface, & PID
│       │   ├── pid.py             # implementasi kontroler PID & anti-windup
│       │   └── test/
│       │       └── test_pid.py    # unit test kontroler PID (unittest)
│       ├── robot_description/     # URDF/Xacro, mesh (LFS)
│       ├── robot_navigation/      # Nav2, SLAM
│       └── robot_perception/      # deteksi objek, AI
├── .gitattributes                 # konsistensi line ending & aturan Git LFS
├── .gitignore                     # daftar file/folder yang diabaikan Git
└── README.md                      # dokumentasi utama proyek
```
