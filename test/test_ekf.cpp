// Copyright 2026 Ssnrgz. MIT License.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "sensor_fusion_cpp/ekf.hpp"

using sensor_fusion::UnicycleEkf;
using sensor_fusion::wrap_angle;
using State = UnicycleEkf::State;

namespace
{
UnicycleEkf at(double x, double y, double th, double v, double w)
{
  UnicycleEkf ekf;
  State s;
  s << x, y, th, v, w;
  ekf.reset(s, UnicycleEkf::Cov::Identity() * 0.01);
  return ekf;
}
}  // namespace

TEST(Ekf, StraightLineMotion)
{
  auto ekf = at(0, 0, 0, 1.0, 0);
  for (int i = 0; i < 100; ++i) {ekf.predict(0.01);}
  EXPECT_NEAR(ekf.state()(UnicycleEkf::X), 1.0, 1e-9);
  EXPECT_NEAR(ekf.state()(UnicycleEkf::Y), 0.0, 1e-9);
}

TEST(Ekf, FullCircleReturnsToStart)
{
  const double w = 0.5;
  auto ekf = at(0, 0, 0, 0.5, w);
  const int n = 20000;
  const double dt = (2 * M_PI / w) / n;
  for (int i = 0; i < n; ++i) {ekf.predict(dt);}
  EXPECT_NEAR(ekf.state()(UnicycleEkf::X), 0.0, 1e-3);
  EXPECT_NEAR(ekf.state()(UnicycleEkf::Y), 0.0, 1e-3);
  EXPECT_NEAR(wrap_angle(ekf.state()(UnicycleEkf::THETA)), 0.0, 1e-9);
}

TEST(Ekf, JacobianMatchesFiniteDifferences)
{
  State s;
  s << 1.0, -2.0, 0.7, 0.8, -0.3;
  const double dt = 0.1;
  const auto f = UnicycleEkf::motion_jacobian(s, dt);
  for (int j = 0; j < UnicycleEkf::kN; ++j) {
    State d = State::Zero();
    d(j) = 1e-6;
    State diff = (UnicycleEkf::motion(s + d, dt) - UnicycleEkf::motion(s - d, dt)) / 2e-6;
    for (int i = 0; i < UnicycleEkf::kN; ++i) {
      EXPECT_NEAR(f(i, j), diff(i), 1e-6) << "d f" << i << " / d s" << j;
    }
  }
}

TEST(Ekf, NonPositiveDtIsIgnored)
{
  auto ekf = at(0, 0, 0, 1.0, 0);
  const auto before = ekf.state();
  ekf.predict(0.0);
  ekf.predict(-1.0);
  ekf.predict(std::nan(""));
  EXPECT_TRUE(ekf.state().isApprox(before));
}

TEST(Ekf, AngleWrapsIntoRange)
{
  EXPECT_NEAR(wrap_angle(3 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(wrap_angle(-3 * M_PI), M_PI, 1e-12);
  auto ekf = at(0, 0, M_PI - 0.01, 0, 1.0);
  ekf.predict(0.1);
  EXPECT_LE(ekf.state()(UnicycleEkf::THETA), M_PI);
  EXPECT_GT(ekf.state()(UnicycleEkf::THETA), -M_PI);
}

TEST(Ekf, GyroUpdateWeighsByVariance)
{
  auto ekf = at(0, 0, 0, 0, 0.0);  // prior omega 0, variance 0.01
  const double prior_var = ekf.covariance()(UnicycleEkf::OMEGA, UnicycleEkf::OMEGA);
  ekf.update_gyro(1.0, 0.01);       // equal variance -> halfway
  EXPECT_NEAR(ekf.state()(UnicycleEkf::OMEGA), 0.5, 1e-9);
  EXPECT_NEAR(ekf.covariance()(UnicycleEkf::OMEGA, UnicycleEkf::OMEGA), prior_var / 2, 1e-12);
}

TEST(Ekf, CovarianceStaysSymmetricPositiveDefinite)
{
  auto ekf = at(0, 0, 0, 0.3, 0.2);
  for (int i = 0; i < 5000; ++i) {
    ekf.predict(0.02);
    ekf.update_wheel_odometry(0.3, 0.2, 1e-3, 1e-3);
    ekf.update_gyro(0.2, 1e-5);
  }
  const auto & p = ekf.covariance();
  EXPECT_TRUE(p.isApprox(p.transpose(), 1e-12));
  Eigen::SelfAdjointEigenSolver<UnicycleEkf::Cov> es(p);
  EXPECT_GT(es.eigenvalues().minCoeff(), 0.0);
}

// The point of the fusion: wheel slip biases the wheel yaw rate (+15 %), while the gyro is
// unbiased but noisy. Fusing both must track heading better than wheel odometry alone.
TEST(Ekf, GyroFusionReducesHeadingDriftFromWheelSlip)
{
  const double v = 0.25, w = 0.4, dt = 0.02, t_end = 60.0;
  std::mt19937 rng(42);
  std::normal_distribution<double> gyro_noise(0.0, 0.02), wheel_noise(0.0, 0.01);

  auto wheel_only = at(0, 0, 0, v, w);
  auto fused = at(0, 0, 0, v, w);
  double true_theta = 0.0;
  for (double t = 0; t < t_end; t += dt) {
    true_theta += w * dt;
    const double wheel_w = 1.15 * w + wheel_noise(rng);
    const double wheel_v = v + wheel_noise(rng);
    for (auto * f : {&wheel_only, &fused}) {
      f->predict(dt);
      f->update_wheel_odometry(wheel_v, wheel_w, 1e-4, 0.05);
    }
    fused.update_gyro(w + gyro_noise(rng), 0.02 * 0.02);
  }
  const double err_wheel = std::abs(wrap_angle(wheel_only.state()(UnicycleEkf::THETA) - true_theta));
  const double err_fused = std::abs(wrap_angle(fused.state()(UnicycleEkf::THETA) - true_theta));
  EXPECT_GT(err_wheel, 1.0);                 // 15 % of 24 rad of turning
  EXPECT_LT(err_fused, 0.2 * err_wheel);
}
