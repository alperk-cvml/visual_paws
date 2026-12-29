// Runs without a GPU and without cuVSLAM: only the rules around the library.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <stdexcept>

#include "../src/stereo_rules.hpp"

using localization_cuvslam::is_new_pose;
using localization_cuvslam::level_place;
using localization_cuvslam::map_from_base;
using localization_cuvslam::stereo_pair;
using localization_cuvslam::Tracking;
using localization_cuvslam::UnseenMotion;

namespace
{

// The simulated ZED 2i of this repository: 1280x720, fx 528, baseline 12 cm.
sensor_msgs::msg::CameraInfo camera_info(double tx)
{
  sensor_msgs::msg::CameraInfo info;
  info.width = 1280;
  info.height = 720;
  info.k = {600.0, 0.0, 600.0, 0.0, 600.0, 300.0, 0.0, 0.0, 1.0};  // of the raw picture: not to be used
  info.p = {528.0, 0.0, 640.0, tx, 0.0, 528.0, 360.0, 0.0, 0.0, 0.0, 1.0, 0.0};
  return info;
}

const auto kLeft = camera_info(0.0);
const auto kRight = camera_info(-528.0 * 0.12);

Eigen::Matrix3d rpy(double roll, double pitch, double yaw)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

Eigen::Isometry3d pose_of(double roll, double pitch, double yaw, Eigen::Vector3d at = {0, 0, 0})
{
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = rpy(roll, pitch, yaw);
  out.translation() = at;
  return out;
}

double heading(const Eigen::Isometry3d & p) {return std::atan2(p.linear()(1, 0), p.linear()(0, 0));}

// base_link at the first picture: the camera is at the origin, 12.5 cm in front of it
const Eigen::Isometry3d kFirst = pose_of(0, 0, 0, {-0.125, 0.0, -0.014});

}  // namespace

// ── camera_info ───────────────────────────────────────────────────────────

TEST(CameraInfo, RectifiedValuesAndBaselineComeFromP)
{
  const auto pair = stereo_pair(kLeft, kRight);
  EXPECT_EQ(pair.width, 1280);
  EXPECT_EQ(pair.height, 720);
  EXPECT_DOUBLE_EQ(pair.left.fx, 528.0);
  EXPECT_DOUBLE_EQ(pair.left.fy, 528.0);
  EXPECT_DOUBLE_EQ(pair.left.cx, 640.0);
  EXPECT_DOUBLE_EQ(pair.left.cy, 360.0);
  EXPECT_NEAR(pair.baseline, 0.12, 1e-12);
}

TEST(CameraInfo, UnusableValuesAreRefused)
{
  EXPECT_THROW(stereo_pair(kLeft, kLeft), std::invalid_argument);   // no baseline
  EXPECT_THROW(stereo_pair(kRight, kLeft), std::invalid_argument);  // topics swapped
  const sensor_msgs::msg::CameraInfo empty;
  EXPECT_THROW(stereo_pair(empty, empty), std::invalid_argument);   // not calibrated
  auto small = kRight;
  small.width = 640;
  EXPECT_THROW(stereo_pair(kLeft, small), std::invalid_argument);   // two sizes
}

// ── pose ──────────────────────────────────────────────────────────────────

TEST(Pose, MapAxesFollowRep103)
{
  // Camera moved 1 forward (z), 2 right (x), 3 down (y); camera and base coincide.
  Eigen::Isometry3d moved = Eigen::Isometry3d::Identity();
  moved.translation() = Eigen::Vector3d(2.0, 3.0, 1.0);
  Eigen::Isometry3d optical_from_base = Eigen::Isometry3d::Identity();
  optical_from_base.linear() << 0, -1, 0, 0, 0, -1, 1, 0, 0;
  const auto pose = map_from_base(moved, optical_from_base);
  EXPECT_TRUE(pose.translation().isApprox(Eigen::Vector3d(1.0, -2.0, -3.0)));
  EXPECT_TRUE(pose.linear().isApprox(Eigen::Matrix3d::Identity()));
}

TEST(Pose, TurnsAboutTheCameraNotTheBase)
{
  // Camera 0.2 m in front of the base; the robot turns 90 deg to the left
  // about the camera. The base ends 0.2 m to the right of the camera.
  Eigen::Isometry3d turned = Eigen::Isometry3d::Identity();
  turned.linear() = Eigen::AngleAxisd(-M_PI_2, Eigen::Vector3d::UnitY()).toRotationMatrix();  // y is down
  Eigen::Isometry3d optical_from_base = Eigen::Isometry3d::Identity();
  optical_from_base.linear() << 0, -1, 0, 0, 0, -1, 1, 0, 0;
  optical_from_base.translation() = Eigen::Vector3d(0.0, 0.0, -0.2);
  const auto pose = map_from_base(turned, optical_from_base);
  EXPECT_TRUE(pose.translation().isApprox(Eigen::Vector3d(0.0, -0.2, 0.0), 1e-9));
  EXPECT_TRUE((pose.linear() * Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d::UnitY(), 1e-9));
}

// ── lost tracking ─────────────────────────────────────────────────────────

/// A pose at a place, turned about the y axis of the camera, which is the robot's heading.
Eigen::Isometry3d at(double x, double y, double z, double turn = 0.0)
{
  return Eigen::Translation3d(x, y, z) * Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitY());
}

TEST(Lost, ZerosMarkAPoseThatIsOnlyRepeated)
{
  std::array<float, 36> covariance{};
  EXPECT_FALSE(is_new_pose(covariance));
  covariance[0] = 1e-5f;
  EXPECT_TRUE(is_new_pose(covariance));
  covariance[0] = 1.0f;  // what cuVSLAM gives for a camera that stands still
  EXPECT_TRUE(is_new_pose(covariance));
  covariance[0] = std::nanf("");
  EXPECT_FALSE(is_new_pose(covariance));
}

TEST(Lost, SteadyTrackingAddsNothing)
{
  UnseenMotion unseen(1.0, 2.0);
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(unseen.update(0.1 * i, true, at(0.03 * i, 0.0, 0.0)), Tracking::kGood);
  }
  EXPECT_DOUBLE_EQ(unseen.metres(), 0.0);
  EXPECT_DOUBLE_EQ(unseen.radians(), 0.0);
}

TEST(Lost, TheTimeWithoutTrackingStaysInEveryLaterPose)
{
  UnseenMotion unseen(1.0, 2.0);
  unseen.update(0.0, true, at(0, 0, 0));
  EXPECT_EQ(unseen.update(0.1, false, at(0, 0, 0)), Tracking::kLost);
  EXPECT_EQ(unseen.update(0.5, false, at(0, 0, 0)), Tracking::kLost);  // cuVSLAM starts again here, at the old pose
  EXPECT_EQ(unseen.update(0.6, true, at(0.02, 0, 0)), Tracking::kResumed);
  EXPECT_NEAR(unseen.metres(), 0.5, 1e-12);
  EXPECT_NEAR(unseen.radians(), 1.0, 1e-12);
  EXPECT_EQ(unseen.update(0.7, true, at(0.04, 0, 0)), Tracking::kGood);
  EXPECT_NEAR(unseen.metres(), 0.5, 1e-12);
}

TEST(Lost, NothingIsUnseenBeforeTheFirstPose)
{
  UnseenMotion unseen(1.0, 2.0);
  EXPECT_EQ(unseen.update(0.0, false, at(0, 0, 0)), Tracking::kLost);
  EXPECT_EQ(unseen.update(3.0, true, at(0, 0, 0)), Tracking::kGood);
  EXPECT_DOUBLE_EQ(unseen.metres(), 0.0);
}

TEST(Lost, AStepTheRobotCannotMakeIsAJump)
{
  UnseenMotion unseen(1.0, 2.0);
  unseen.update(0.0, true, at(0, 0, 0));
  EXPECT_EQ(unseen.update(0.1, true, at(0.3, 0, 0)), Tracking::kJumped);
  EXPECT_NEAR(unseen.metres(), 0.3, 1e-12);
  EXPECT_EQ(unseen.update(0.2, true, at(0.32, 0, 0)), Tracking::kGood);
  // A few centimetres between two pictures at 60 Hz are noise, not a jump.
  EXPECT_EQ(unseen.update(0.216, true, at(0.37, 0, 0)), Tracking::kGood);
}

TEST(Lost, ATurnTheRobotCannotMakeIsAJumpToo)
{
  UnseenMotion unseen(1.0, 2.0);
  unseen.update(0.0, true, at(0, 0, 0));
  EXPECT_EQ(unseen.update(0.1, true, at(0, 0, 0, 0.15)), Tracking::kGood);
  EXPECT_EQ(unseen.update(0.2, true, at(0, 0, 0, 0.45)), Tracking::kJumped);
  EXPECT_NEAR(unseen.radians(), 0.3, 1e-9);
  EXPECT_NEAR(unseen.metres(), 0.0, 1e-12);
  EXPECT_EQ(unseen.update(0.3, true, at(0, 0, 0, 0.50)), Tracking::kGood);
}

// ── level start ───────────────────────────────────────────────────────────

class LevelStart : public ::testing::TestWithParam<std::pair<double, double>> {};

TEST_P(LevelStart, TheFirstPoseLeansLikeTheRobotAndLooksAlongX)
{
  const auto [roll, pitch] = GetParam();
  // odom is somewhere else and turned: only its roll and pitch count
  const auto odom_from_base = pose_of(roll, pitch, 2.1, {7.0, -3.0, 0.2});

  const auto place = level_place(kFirst, odom_from_base);
  const auto placed = place * kFirst;

  EXPECT_TRUE(placed.linear().isApprox(rpy(roll, pitch, 0), 1e-9)) << placed.matrix();
  // The camera stays at the origin
  EXPECT_LT((placed * Eigen::Vector3d(0.125, 0.0, 0.014)).norm(), 1e-9);
  // What is seen from the level robot later is level in the map
  const Eigen::Isometry3d upright = kFirst * pose_of(roll, pitch, 0).inverse();
  EXPECT_TRUE((place * upright).linear().isApprox(Eigen::Matrix3d::Identity(), 1e-9));
}

INSTANTIATE_TEST_SUITE_P(Leans, LevelStart, ::testing::Values(
    std::pair{0.0, 0.0}, std::pair{0.2, 0.0}, std::pair{0.0, -0.3},
    std::pair{0.35, 0.25}, std::pair{-0.35, 0.25}));

TEST(LevelStartPlace, ACameraMountedAtAnAngleDoesNotTiltTheMap)
{
  // The camera looks 0.3 rad down and 0.5 rad to the left; the map starts along its view
  const auto base = pose_of(0.0, 0.3, 0.5).inverse();
  const auto placed = level_place(base, pose_of(0.0, 0.0, 1.0)) * base;
  EXPECT_NEAR(placed.linear()(2, 2), 1.0, 1e-9);
  EXPECT_NEAR(heading(placed), heading(base), 1e-9);
}
