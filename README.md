# sensor_fusion_cpp — Odometri + IMU EKF (ROS 2 Humble)

[![CI](https://github.com/Ssnrgz/ros2-kalman-filter-cpp/actions/workflows/ci.yml/badge.svg)](https://github.com/Ssnrgz/ros2-kalman-filter-cpp/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

Diferansiyel sürüşlü robotlar için C++17 ve Eigen ile sıfırdan yazılmış bir **Genişletilmiş Kalman Filtresi**. Tekerlek odometrisinin hız ölçümlerini IMU jiroskobuyla birleştirir ve `/odometry/filtered` yayınlar. `robot_localization` gibi hazır bir paket kullanılmadı.

▶ Çalışma videosu: <https://www.youtube.com/watch?v=Vz0V075BGaM>

*English summary below.*

## Model

Durum vektörü: `s = [x, y, θ, v, ω]`

| Adım | Denklem |
| --- | --- |
| Tahmin (tek tekerlekli araç modeli) | `x += v·cosθ·dt`, `y += v·sinθ·dt`, `θ += ω·dt`, `v`/`ω` sabit kabul edilir; belirsizlik ivme gürültüsüyle (`process_noise.*`) artar |
| Jacobian | `∂x/∂θ = −v·sinθ·dt`, `∂x/∂v = cosθ·dt`, `∂y/∂θ = v·cosθ·dt`, `∂y/∂v = sinθ·dt`, `∂θ/∂ω = dt` |
| Güncelleme 1: tekerlek odometrisi | `z = [v, ω]` (`/odom` twist) |
| Güncelleme 2: IMU jiroskobu | `z = ω` (`/imu` angular_velocity.z) |

- `dt` her mesajın zaman damgasından hesaplanır. Sırası karışık gelen eski ölçümler atılır. `max_dt` süresinden uzun veri kesintisinden sonra filtre yeniden başlatılır.
- Kovaryans güncellemesi Joseph formunda yapılır. Kalman kazancı matris tersi alınmadan LDLᵀ çözümüyle hesaplanır.
- Mesajda kovaryans 0 olarak gelirse (Gazebo eklentilerinde böyle gelir) `config/ekf.yaml` içindeki varsayılan varyanslar kullanılır.

**Ne kazandırır?** Tekerlek kaydığında odometrinin dönüş hızı yanlış ölçülür ve yön hatası zamanla birikir. Jiroskop kaymadan etkilenmez; EKF iki kaynağı varyanslarına göre ağırlıklandırır. Konum hâlâ hızların integraliyle bulunur. Mutlak bir referans (GPS, harita eşleştirme gibi) olmadığından uzun vadede konum sürüklenmesi sıfırlanmaz, yalnızca yavaşlar.

## Sonuçlar

| Deney | Yalnızca tekerlek odometrisi | EKF (odometri + jiroskop) |
| --- | --- | --- |
| Birim testi: 60 s dönüş, tekerlek yaw hızında %15 kayma + gürültü | > 1 rad yön hatası | < bunun %20'si |
| Canlı düğüm: 15 s, %15 kayma | 0,90 rad | 0,007 rad |

## Çalıştırma

```bash
colcon build --packages-select sensor_fusion_cpp && source install/setup.bash

export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py      # 1. terminal
ros2 launch sensor_fusion_cpp fusion.launch.py                 # 2. terminal
```

| Topic | Yön | Tip |
| --- | --- | --- |
| `/odom` | giriş | `nav_msgs/Odometry` |
| `/imu` | giriş | `sensor_msgs/Imu` |
| `/odometry/filtered` | çıkış | `nav_msgs/Odometry` (kovaryanslı) |
| `/filtered_pose` | çıkış | `geometry_msgs/PoseStamped` (RViz için) |

TF yayını varsayılan olarak kapalıdır, çünkü TurtleBot3 `odom → base_footprint` dönüşümünü zaten yayınlar. Gerekirse `publish_tf: true` ile açılır.

## Testler

```bash
colcon test --packages-select sensor_fusion_cpp && colcon test-result --verbose
```

8 gtest şunları doğrular: düz ve dairesel hareket, Jacobian'ın sonlu farklarla uyumu, geçersiz `dt`'nin yok sayılması, açı sarmalama, varyansa göre ağırlıklandırma, kovaryansın simetrik ve pozitif tanımlı kalması ve jiroskop füzyonunun kaymadan doğan yön hatasını azaltması. CI her PR'da `ros:humble` içinde `-Werror` ile derleyip testleri çalıştırır.

![Gazebo ve RViz](docs/pictures/gazebo_rviz.png)

---

## English summary

A from-scratch EKF (C++17, Eigen) for differential-drive robots. Its state is `[x, y, θ, v, ω]`, propagated with a unicycle model and its analytic Jacobian. It fuses the wheel-odometry twist `(v, ω)` with the IMU gyro yaw rate and publishes `/odometry/filtered` with covariance.

- **Timing:** Each step uses the real `dt` from message stamps. Out-of-order measurements are dropped, and long gaps re-initialise the filter.
- **Numerics:** The covariance update uses the Joseph form, and the gain is computed with an LDLᵀ solve instead of a matrix inverse.
- **Effect:** The gyro removes heading drift caused by wheel slip. Position drift is slowed but not bounded, because there is no absolute reference.
- **Tests:** 8 gtests cover motion, the Jacobian against finite differences, covariance properties and the slip scenario. CI runs them on every PR.
