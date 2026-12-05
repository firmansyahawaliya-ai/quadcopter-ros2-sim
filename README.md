# Compact 3D Quadcopter Simulation (ROS 2 Lyrical + Gazebo Jetty)

Simulasi quadcopter 3D kompak (~32.5 cm) di arena indoor lengkap dengan helipad, gerbang terbang, kamera depan, IMU, odometry 3D, dan kontrol terbang keyboard/otonom.

## Build
```bash
cd ~/quadcopter_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## Menjalankan Simulasi (Terminal 1)
```bash
source ~/quadcopter_ws/install/setup.bash
ros2 launch quadcopter_sim sim.launch.py
```

## Kontrol Terbang Keyboard & Demo Otonom (Terminal 2)
```bash
source ~/quadcopter_ws/install/setup.bash
ros2 run quadcopter_sim quad_teleop
```
Tombol utama:
- `t` : Auto Takeoff ke 1.2 m & hover
- `g` : Auto Land & matikan motor
- `w / s` : Maju / Mundur
- `a / d` : Geser Kiri / Kanan
- `r / f` : Naik / Turun
- `q / e` : Putar Kiri / Kanan (Yaw)
- `Space` : Hover diam di tempat
- `1` : Demo terbang kotak otonom
