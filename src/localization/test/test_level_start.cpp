// The first map stands level, whatever the robot does at the first picture.
#include <gtest/gtest.h>

#include "../src/map_anchor.hpp"

namespace
{
const char address[2] = {};  // to tell the maps apart
const void * const A = &address[0];
const void * const B = &address[1];

Eigen::Matrix3f rpy(float roll, float pitch, float yaw)
{
    return (Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()) *
            Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
            Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX())).toRotationMatrix();
}

Eigen::Isometry3f pose(float roll, float pitch, float yaw, Eigen::Vector3f at = {0, 0, 0})
{
    Eigen::Isometry3f out = Eigen::Isometry3f::Identity();
    out.linear() = rpy(roll, pitch, yaw);
    out.translation() = at;
    return out;
}

const auto unused = []() -> Eigen::Isometry3f {
    ADD_FAILURE() << "asked for the odometry without need";
    return Eigen::Isometry3f::Identity();
};

// base_link at the first picture: the camera is at the origin, 12.5 cm in front of it
const Eigen::Isometry3f first = pose(0, 0, 0, {-0.125f, 0.0f, -0.014f});
}  // namespace

class LevelStart : public ::testing::TestWithParam<std::pair<float, float>> {};

TEST_P(LevelStart, TheFirstPoseLeansLikeTheRobotAndLooksAlongX)
{
    const auto [roll, pitch] = GetParam();
    // odom is somewhere else and turned: only its roll and pitch count
    const auto odom_from_base = pose(roll, pitch, 2.1f, {7.0f, -3.0f, 0.2f});

    MapAnchor anchor;
    anchor.start(levelPlace(first, odom_from_base));
    const auto placed = anchor.update({A}, first, unused);

    ASSERT_TRUE(placed);
    EXPECT_TRUE(placed->linear().isApprox(rpy(roll, pitch, 0), 1e-5f)) << placed->matrix();
    // The camera stays at the origin
    const Eigen::Vector3f camera = *placed * Eigen::Vector3f(0.125f, 0.0f, 0.014f);
    EXPECT_LT(camera.norm(), 1e-6f);
    // What ORB-SLAM3 sees straight up from the level robot is straight up in the map
    const Eigen::Isometry3f upright = first * pose(roll, pitch, 0).inverse();
    const auto later = anchor.update({A}, upright, unused);
    EXPECT_TRUE(later->linear().isApprox(Eigen::Matrix3f::Identity(), 1e-5f)) << later->matrix();
}

INSTANTIATE_TEST_SUITE_P(Leans, LevelStart, ::testing::Values(
    std::pair{0.0f, 0.0f}, std::pair{0.2f, 0.0f}, std::pair{0.0f, -0.3f},
    std::pair{0.35f, 0.25f}, std::pair{-0.35f, 0.25f}));

TEST(LevelStartPlace, ACameraMountedAtAnAngleDoesNotTiltTheMap)
{
    // The camera looks 0.3 rad down and 0.5 rad to the left; the map starts along its view
    const auto base = pose(0.0f, 0.3f, 0.5f).inverse();
    const auto placed = levelPlace(base, pose(0.0f, 0.0f, 1.0f)) * base;
    EXPECT_NEAR(placed.linear()(2, 2), 1.0f, 1e-5f);
    const auto yaw = [](const Eigen::Isometry3f & p) {
        return std::atan2(p.linear()(1, 0), p.linear()(0, 0));
    };
    EXPECT_NEAR(yaw(placed), yaw(base), 1e-5f);
}

TEST(LevelStartPlace, IsKeptByLaterMapsAndByAMerge)
{
    MapAnchor anchor;
    EXPECT_FALSE(anchor.started());
    anchor.start(levelPlace(first, pose(0.2f, -0.1f, 0.0f)));
    anchor.update({A}, first, unused);
    EXPECT_TRUE(anchor.started());

    // Lost. The new map begins with the robot upright, half a metre on.
    anchor.lost();
    const auto motion = pose(0.2f, -0.1f, 0.0f).inverse() * pose(0, 0, 0, {0.5f, 0, 0});
    const auto on = anchor.update({B}, first, [&]() {return motion;});
    EXPECT_TRUE(on->linear().isApprox(Eigen::Matrix3f::Identity(), 1e-5f)) << on->matrix();

    // Merged back into the first map
    EXPECT_FALSE(anchor.update({A}, first, unused));
    const auto back = anchor.update({A}, first, unused);
    EXPECT_TRUE(back->linear().isApprox(rpy(0.2f, -0.1f, 0.0f), 1e-5f)) << back->matrix();
}
