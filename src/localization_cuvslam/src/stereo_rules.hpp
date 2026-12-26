// What the node decides around cuVSLAM, free of cuVSLAM itself so that it can be tested without a GPU.
#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <optional>
#include <sensor_msgs/msg/camera_info.hpp>
#include <stdexcept>

namespace localization_cuvslam
{

struct Intrinsics
{
  double fx, fy, cx, cy;
};

struct StereoPair
{
  int width, height;
  Intrinsics left, right;
  double baseline;  // metres
};

/// The rectified pair from its camera_info (P, the values after rectification).
inline StereoPair stereo_pair(
  const sensor_msgs::msg::CameraInfo & left, const sensor_msgs::msg::CameraInfo & right)
{
  if (left.p[0] <= 0.0 || right.p[0] <= 0.0) {
    throw std::invalid_argument("camera_info has no projection matrix P: the camera is not calibrated");
  }
  if (left.width != right.width || left.height != right.height) {
    throw std::invalid_argument("the left and the right camera_info have different picture sizes");
  }
  const double baseline = left.p[3] / left.p[0] - right.p[3] / right.p[0];
  if (baseline <= 0.0) {
    throw std::invalid_argument(
            "no baseline: P[3] of the right camera_info must be -fx * baseline (are left and right swapped?)");
  }
  const auto intrinsics = [](const auto & p) {return Intrinsics{p[0], p[5], p[2], p[6]};};
  return {static_cast<int>(left.width), static_cast<int>(left.height), intrinsics(left.p), intrinsics(right.p), baseline};
}

/// T_map_base from T_start_camera in optical axes. As in the ORB-SLAM3 node, the map starts at the first camera pose, turned to x forward, y left, z up (REP-103).
inline Eigen::Isometry3d map_from_base(
  const Eigen::Isometry3d & start_from_optical, const Eigen::Isometry3d & optical_from_base)
{
  Eigen::Isometry3d map_from_start = Eigen::Isometry3d::Identity();
  map_from_start.linear() << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  return map_from_start * start_from_optical * optical_from_base;
}

/// False for a pose cuVSLAM only repeats, as after black pictures: it marks that with a covariance of zeros.
/// A variance of about 1 is no such mark. Its solver then had nothing to do because the last pose still fits, as for a camera that stands still.
inline bool is_new_pose(const std::array<float, 36> & covariance_xyz_rpy)
{
  return covariance_xyz_rpy[0] > 0.0f;  // also false for NaN
}

enum class Tracking { kGood, kLost, kResumed, kJumped };

/// How far the robot may have moved without being seen. After a loss cuVSLAM goes on from the last good pose, so what it missed stays in every later pose.
class UnseenMotion
{
public:
  UnseenMotion(double max_speed, double max_turn_rate)
  : max_speed_(max_speed), max_turn_rate_(max_turn_rate) {}

  Tracking update(double stamp, bool tracked, const Eigen::Isometry3d & pose)
  {
    if (!tracked) {
      lost_stamp_ = stamp;
      return Tracking::kLost;
    }
    Tracking result = Tracking::kGood;
    if (stamp_) {
      const double step = (pose.translation() - pose_.translation()).norm();
      const double turn = Eigen::AngleAxisd(pose_.rotation().transpose() * pose.rotation()).angle();
      const double time = std::max(stamp - *stamp_, 0.1);  // below that, noise is faster than any robot
      if (lost_stamp_ && *lost_stamp_ > *stamp_) {
        metres_ += max_speed_ * (*lost_stamp_ - *stamp_);
        radians_ += max_turn_rate_ * (*lost_stamp_ - *stamp_);
        result = Tracking::kResumed;
      } else if (step > max_speed_ * time || turn > max_turn_rate_ * time) {
        metres_ += step;
        radians_ += turn;
        result = Tracking::kJumped;
      }
    }
    stamp_ = stamp;
    pose_ = pose;
    return result;
  }

  double metres() const {return metres_;}
  double radians() const {return radians_;}

private:
  double max_speed_, max_turn_rate_;
  double metres_ = 0.0, radians_ = 0.0;
  std::optional<double> stamp_, lost_stamp_;
  Eigen::Isometry3d pose_ = Eigen::Isometry3d::Identity();
};

}  // namespace localization_cuvslam
