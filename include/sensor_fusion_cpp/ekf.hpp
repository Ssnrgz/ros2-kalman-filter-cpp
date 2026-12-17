// Copyright 2026 Ssnrgz. MIT License.
#pragma once

#include <Eigen/Dense>

namespace sensor_fusion
{

/// Process noise of the constant-velocity unicycle model (white-noise accelerations).
struct ProcessNoise
{
  double linear_accel = 0.5;    ///< std-dev of longitudinal acceleration [m/s^2]
  double angular_accel = 1.0;   ///< std-dev of yaw acceleration [rad/s^2]
};

/**
 * Extended Kalman filter for a planar unicycle (differential-drive) robot.
 *
 * State s = [x, y, theta, v, omega]:
 *   x, y   position in the world (odom) frame [m]
 *   theta  heading [rad], kept in (-pi, pi]
 *   v      forward speed in the body frame [m/s]
 *   omega  yaw rate [rad/s]
 *
 * Motion model (nonlinear in theta, hence the EKF):
 *   x'     = x + v cos(theta) dt
 *   y'     = y + v sin(theta) dt
 *   theta' = theta + omega dt
 *   v', omega' = v, omega   (driven by acceleration noise)
 *
 * Measurements are linear in the state: wheel odometry twist (v, omega) and IMU gyro (omega).
 * ROS-independent so it can be unit-tested.
 */
class UnicycleEkf
{
public:
  static constexpr int kN = 5;
  using State = Eigen::Matrix<double, kN, 1>;
  using Cov = Eigen::Matrix<double, kN, kN>;

  enum Index { X = 0, Y = 1, THETA = 2, V = 3, OMEGA = 4 };

  explicit UnicycleEkf(const ProcessNoise & noise = ProcessNoise{});

  /// Reset to a state with a diagonal covariance.
  void reset(const State & s, const Cov & p);

  /// Propagate the state by dt seconds. dt <= 0 is ignored.
  void predict(double dt);

  /// Fuse a wheel-odometry twist measurement (body-frame forward speed and yaw rate).
  void update_wheel_odometry(double v, double omega, double var_v, double var_omega);

  /// Fuse an IMU gyro yaw-rate measurement.
  void update_gyro(double omega, double var_omega);

  const State & state() const {return s_;}
  const Cov & covariance() const {return p_;}

  /// Motion model and its Jacobian, exposed for testing.
  static State motion(const State & s, double dt);
  static Cov motion_jacobian(const State & s, double dt);

private:
  template<int M>
  void update(
    const Eigen::Matrix<double, M, 1> & z,
    const Eigen::Matrix<double, M, kN> & h,
    const Eigen::Matrix<double, M, M> & r);

  ProcessNoise noise_;
  State s_;
  Cov p_;
};

/// Wrap an angle to (-pi, pi].
double wrap_angle(double a);

}  // namespace sensor_fusion
