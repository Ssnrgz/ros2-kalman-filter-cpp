// Copyright 2026 Ssnrgz. MIT License.
#include "sensor_fusion_cpp/ekf.hpp"

#include <cmath>

namespace sensor_fusion
{

double wrap_angle(double a)
{
  a = std::remainder(a, 2.0 * M_PI);
  return a <= -M_PI ? a + 2.0 * M_PI : a;
}

UnicycleEkf::UnicycleEkf(const ProcessNoise & noise)
: noise_(noise)
{
  reset(State::Zero(), Cov::Identity());
}

void UnicycleEkf::reset(const State & s, const Cov & p)
{
  s_ = s;
  s_(THETA) = wrap_angle(s_(THETA));
  p_ = p;
}

UnicycleEkf::State UnicycleEkf::motion(const State & s, double dt)
{
  State n = s;
  n(X) += s(V) * std::cos(s(THETA)) * dt;
  n(Y) += s(V) * std::sin(s(THETA)) * dt;
  n(THETA) = wrap_angle(s(THETA) + s(OMEGA) * dt);
  return n;
}

UnicycleEkf::Cov UnicycleEkf::motion_jacobian(const State & s, double dt)
{
  Cov f = Cov::Identity();
  const double c = std::cos(s(THETA));
  const double sn = std::sin(s(THETA));
  f(X, THETA) = -s(V) * sn * dt;
  f(X, V) = c * dt;
  f(Y, THETA) = s(V) * c * dt;
  f(Y, V) = sn * dt;
  f(THETA, OMEGA) = dt;
  return f;
}

void UnicycleEkf::predict(double dt)
{
  if (!(dt > 0.0)) {
    return;
  }
  const Cov f = motion_jacobian(s_, dt);

  // Discrete white-noise acceleration model: noise enters through G * [a, alpha].
  Eigen::Matrix<double, kN, 2> g = Eigen::Matrix<double, kN, 2>::Zero();
  const double half_dt2 = 0.5 * dt * dt;
  g(X, 0) = half_dt2 * std::cos(s_(THETA));
  g(Y, 0) = half_dt2 * std::sin(s_(THETA));
  g(V, 0) = dt;
  g(THETA, 1) = half_dt2;
  g(OMEGA, 1) = dt;
  const Eigen::Vector2d q_diag(
    noise_.linear_accel * noise_.linear_accel, noise_.angular_accel * noise_.angular_accel);

  s_ = motion(s_, dt);
  p_ = f * p_ * f.transpose() + g * q_diag.asDiagonal() * g.transpose();
  p_ = 0.5 * (p_ + p_.transpose());
}

template<int M>
void UnicycleEkf::update(
  const Eigen::Matrix<double, M, 1> & z,
  const Eigen::Matrix<double, M, kN> & h,
  const Eigen::Matrix<double, M, M> & r)
{
  const Eigen::Matrix<double, M, 1> y = z - h * s_;
  const Eigen::Matrix<double, M, M> s = h * p_ * h.transpose() + r;
  // K = P H^T S^-1, solved without forming the inverse.
  const Eigen::Matrix<double, kN, M> k = s.ldlt().solve(h * p_).transpose();

  s_ += k * y;
  s_(THETA) = wrap_angle(s_(THETA));

  // Joseph form keeps P symmetric positive semi-definite despite round-off.
  const Cov i_kh = Cov::Identity() - k * h;
  p_ = i_kh * p_ * i_kh.transpose() + k * r * k.transpose();
  p_ = 0.5 * (p_ + p_.transpose());
}

void UnicycleEkf::update_wheel_odometry(double v, double omega, double var_v, double var_omega)
{
  Eigen::Matrix<double, 2, kN> h = Eigen::Matrix<double, 2, kN>::Zero();
  h(0, V) = 1.0;
  h(1, OMEGA) = 1.0;
  update<2>(Eigen::Vector2d(v, omega), h, Eigen::Vector2d(var_v, var_omega).asDiagonal());
}

void UnicycleEkf::update_gyro(double omega, double var_omega)
{
  Eigen::Matrix<double, 1, kN> h = Eigen::Matrix<double, 1, kN>::Zero();
  h(0, OMEGA) = 1.0;
  update<1>(
    Eigen::Matrix<double, 1, 1>(omega), h, Eigen::Matrix<double, 1, 1>(var_omega));
}

}  // namespace sensor_fusion
