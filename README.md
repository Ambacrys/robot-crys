# robot-crys

Repositori monorepo robotika sesuai Contoh 5.2 pada Modul Version Control & CI/CD untuk Robotika.

## Struktur Monorepo
- `hardware/` — Skematik KiCad, BOM, tautan CAD
- `firmware/` — Low level: STM32/ESP32 (PlatformIO/CMake)
- `ros2_ws/src/` — Workspace ROS 2:
  - `robot_description/` — URDF/Xacro, mesh (LFS)
  - `robot_control/` — `ros2_control`, hardware interface, dan kontroler PID (`pid.py`)
  - `robot_navigation/` — Nav2, SLAM
  - `robot_perception/` — Deteksi objek, AI
- `docker/` — Lingkungan build yang reproducible
- `docs/` — Arsitektur, ADR, panduan
- `.github/workflows/` — Definisi pipeline CI/CD

## Menjalankan Unit Test secara Lokal
```bash
python3 -m unittest discover -s ros2_ws/src/robot_control/tests -v
```
