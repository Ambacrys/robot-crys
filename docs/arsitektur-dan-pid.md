# Arsitektur Monorepo dan Kontroler PID

## Struktur Folder
Mengikuti Contoh 5.2 pada Modul Version Control & CI/CD untuk Robotika, kode PID diletakkan pada `ros2_ws/src/robot_control/`.

## Rumus PID Diskrit
- Error: `e(t) = setpoint - measured`
- Integral: `I(t) = I(t - dt) + e(t) * dt`
- Derivative: `D(t) = (e(t) - e(t - dt)) / dt`
- Output: `u(t) = Kp * e(t) + Ki * I(t) + Kd * D(t)`
