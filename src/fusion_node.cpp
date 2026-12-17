// Copyright 2026 Ssnrgz. MIT License.
//
// fusion_node: wheel odometry + IMU gyro -> EKF -> /odometry/filtered.

#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_fusion_cpp/ekf.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

using sensor_fusion::UnicycleEkf;

class SensorFusionNode : public rclcpp::Node
{
public:
  SensorFusionNode()
  : Node("sensor_fusion_node")
  {
    sensor_fusion::ProcessNoise noise;
    noise.linear_accel = declare_parameter("process_noise.linear_accel", 0.5);
    noise.angular_accel = declare_parameter("process_noise.angular_accel", 1.0);
    ekf_ = UnicycleEkf(noise);

    // Used when a message reports zero (unknown) covariance, as Gazebo plugins often do.
    wheel_v_var_ = declare_parameter("default_variance.wheel_v", 0.01);
    wheel_omega_var_ = declare_parameter("default_variance.wheel_omega", 0.05);
    gyro_var_ = declare_parameter("default_variance.gyro_omega", 0.0004);
    use_gyro_ = declare_parameter("use_gyro", true);
    max_dt_ = declare_parameter("max_dt", 0.5);
    world_frame_ = declare_parameter<std::string>("world_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    publish_tf_ = declare_parameter("publish_tf", false);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", 10);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("filtered_pose", 10);
    if (publish_tf_) {
      tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    RCLCPP_INFO(
      get_logger(), "EKF ready: odom + %s -> odometry/filtered (%s -> %s, TF %s)",
      use_gyro_ ? "IMU gyro" : "no IMU", world_frame_.c_str(), base_frame_.c_str(),
      publish_tf_ ? "on" : "off");
  }

private:
  static double variance_or(double reported, double fallback)
  {
    return reported > 0.0 ? reported : fallback;
  }

  // Advance the filter to `stamp`. Returns false if the measurement is too old to use.
  bool advance_to(const rclcpp::Time & stamp)
  {
    const double dt = (stamp - filter_time_).seconds();
    if (dt < -max_dt_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Dropping a measurement %.3f s older than the filter", -dt);
      return false;
    }
    if (dt > max_dt_) {
      RCLCPP_WARN(get_logger(), "No data for %.2f s; re-initialising from the next odometry", dt);
      initialized_ = false;
      return false;
    }
    if (dt > 0.0) {
      ekf_.predict(dt);
      filter_time_ = stamp;
    }
    return true;
  }

  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    const rclcpp::Time stamp(m.header.stamp, get_clock()->get_clock_type());
    if (!initialized_) {
      UnicycleEkf::State s;
      s << m.pose.pose.position.x, m.pose.pose.position.y, tf2::getYaw(m.pose.pose.orientation),
        m.twist.twist.linear.x, m.twist.twist.angular.z;
      UnicycleEkf::Cov p = UnicycleEkf::Cov::Zero();
      p.diagonal() << 1e-4, 1e-4, 1e-4, wheel_v_var_, wheel_omega_var_;
      ekf_.reset(s, p);
      filter_time_ = stamp;
      initialized_ = true;
      RCLCPP_INFO(get_logger(), "EKF initialised from odometry");
      publish(stamp);
      return;
    }
    if (!advance_to(stamp)) {
      return;
    }
    ekf_.update_wheel_odometry(
      m.twist.twist.linear.x, m.twist.twist.angular.z,
      variance_or(m.twist.covariance[0], wheel_v_var_),
      variance_or(m.twist.covariance[35], wheel_omega_var_));
    publish(filter_time_);
  }

  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    if (!use_gyro_ || !initialized_ || m.angular_velocity_covariance[0] < 0.0) {
      return;  // covariance[0] == -1 means "no angular velocity" (REP 145)
    }
    const rclcpp::Time stamp(m.header.stamp, get_clock()->get_clock_type());
    if (!advance_to(stamp)) {
      return;
    }
    ekf_.update_gyro(m.angular_velocity.z, variance_or(m.angular_velocity_covariance[8], gyro_var_));
  }

  void publish(const rclcpp::Time & stamp)
  {
    const auto & s = ekf_.state();
    const auto & p = ekf_.covariance();
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, s(UnicycleEkf::THETA));

    nav_msgs::msg::Odometry out;
    out.header.stamp = stamp;
    out.header.frame_id = world_frame_;
    out.child_frame_id = base_frame_;
    out.pose.pose.position.x = s(UnicycleEkf::X);
    out.pose.pose.position.y = s(UnicycleEkf::Y);
    out.pose.pose.orientation = tf2::toMsg(q);
    out.twist.twist.linear.x = s(UnicycleEkf::V);
    out.twist.twist.angular.z = s(UnicycleEkf::OMEGA);

    // 6x6 row-major (x, y, z, roll, pitch, yaw); unobserved axes get a large variance.
    constexpr double kUnobserved = 1e6;
    const int pose_idx[3] = {0, 1, 5};
    const int st_idx[3] = {UnicycleEkf::X, UnicycleEkf::Y, UnicycleEkf::THETA};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        out.pose.covariance[pose_idx[i] * 6 + pose_idx[j]] = p(st_idx[i], st_idx[j]);
      }
    }
    out.pose.covariance[2 * 6 + 2] = out.pose.covariance[3 * 6 + 3] =
      out.pose.covariance[4 * 6 + 4] = kUnobserved;
    out.twist.covariance[0] = p(UnicycleEkf::V, UnicycleEkf::V);
    out.twist.covariance[5] = p(UnicycleEkf::V, UnicycleEkf::OMEGA);
    out.twist.covariance[30] = p(UnicycleEkf::OMEGA, UnicycleEkf::V);
    out.twist.covariance[35] = p(UnicycleEkf::OMEGA, UnicycleEkf::OMEGA);
    for (int i : {7, 14, 21, 28}) {
      out.twist.covariance[i] = kUnobserved;
    }
    odom_pub_->publish(out);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = out.header;
    pose.pose = out.pose.pose;
    pose_pub_->publish(pose);

    if (tf_pub_) {
      geometry_msgs::msg::TransformStamped t;
      t.header = out.header;
      t.child_frame_id = base_frame_;
      t.transform.translation.x = out.pose.pose.position.x;
      t.transform.translation.y = out.pose.pose.position.y;
      t.transform.rotation = out.pose.pose.orientation;
      tf_pub_->sendTransform(t);
    }
  }

  UnicycleEkf ekf_;
  bool initialized_{false};
  rclcpp::Time filter_time_;
  double wheel_v_var_, wheel_omega_var_, gyro_var_, max_dt_;
  bool use_gyro_, publish_tf_;
  std::string world_frame_, base_frame_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorFusionNode>());
  rclcpp::shutdown();
  return 0;
}
