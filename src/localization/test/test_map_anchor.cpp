// ORB-SLAM3 is played by hand here: the maps of the tracked points, and the pose.
#include <gtest/gtest.h>

#include "../src/map_anchor.hpp"

namespace
{
const char address[3] = {};  // to tell the maps apart
const void * const A = &address[0];
const void * const B = &address[1];
const void * const C = &address[2];

Eigen::Isometry3f at(float x, float y = 0.0f, float yaw = 0.0f)
{
    Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
    pose.translation() << x, y, 0.0f;
    pose.linear() = Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    return pose;
}

const auto unused = []() -> Eigen::Isometry3f {
    ADD_FAILURE() << "asked for the odometry without need";
    return Eigen::Isometry3f::Identity();
};
const auto moved = [](float x) {return [x]() {return at(x);};};
const auto no_odometry = moved(0.0f);

void expect_at(const std::optional<Eigen::Isometry3f> & pose, const Eigen::Isometry3f & expected)
{
    ASSERT_TRUE(pose);
    EXPECT_TRUE(pose->isApprox(expected, 1e-4f)) << pose->matrix();
}
}  // namespace

TEST(MapAnchor, LeavesThePosesOfTheFirstMapAlone)
{
    MapAnchor anchor;
    expect_at(anchor.update({A}, at(-0.2f, 0.1f), unused), at(-0.2f, 0.1f));
    expect_at(anchor.update({A, A}, at(5.0f, 1.0f, 0.3f), unused), at(5.0f, 1.0f, 0.3f));
}

TEST(MapAnchor, LostBeforeTheFirstMapChangesNothing)
{
    MapAnchor anchor;
    anchor.lost();
    anchor.lost();
    expect_at(anchor.update({A}, at(0.4f, 0.1f), unused), at(0.4f, 0.1f));
}

TEST(MapAnchor, GoesOnFromTheLastPoseInANewMap)
{
    MapAnchor anchor;
    anchor.update({A}, at(60.0f, 10.0f, M_PI_2), unused);
    anchor.lost();
    // The robot walked 1.5 m forward, which is +y here. The new map starts at 0.
    expect_at(anchor.update({B}, at(0.0f), moved(1.5f)), at(60.0f, 11.5f, M_PI_2));
    expect_at(anchor.update({B}, at(2.0f), unused), at(60.0f, 13.5f, M_PI_2));
}

TEST(MapAnchor, GoesOnWhenTheMapIsClearedInPlace)
{
    MapAnchor anchor;  // a map with 10 keyframes or fewer is used again
    anchor.update({A}, at(3.0f), unused);
    anchor.lost();
    expect_at(anchor.update({A}, at(0.0f), moved(0.5f)), at(3.5f));
}

TEST(MapAnchor, StaysAtTheLastPoseThroughTwoLossesWithoutOdometry)
{
    MapAnchor anchor;
    anchor.update({A}, at(7.0f), unused);
    anchor.lost();
    expect_at(anchor.update({B}, at(0.0f), no_odometry), at(7.0f));
    anchor.lost();
    expect_at(anchor.update({C}, at(0.0f), no_odometry), at(7.0f));
}

TEST(MapAnchor, TakesThePoseAsItIsAfterAMergeIntoTheFirstMap)
{
    MapAnchor anchor;
    anchor.update({A}, at(60.0f), unused);
    anchor.lost();
    anchor.update({B}, at(0.0f), moved(1.0f));
    anchor.update({B}, at(-58.0f), unused);
    // The pose may still be in B when the points are already in A.
    EXPECT_FALSE(anchor.update({B, B, A}, at(-58.5f), unused));
    // The rest of B is moved later: its points are no way back.
    expect_at(anchor.update({B, A, B}, at(1.9f, 0.3f), unused), at(1.9f, 0.3f));
    expect_at(anchor.update({B}, at(1.8f, 0.3f), unused), at(1.8f, 0.3f));
}

TEST(MapAnchor, GoesOnWhenTheFirstMapIsMergedIntoALaterOne)
{
    MapAnchor anchor;
    anchor.update({A}, at(0.0f), unused);
    anchor.lost();
    anchor.update({B}, at(0.0f), moved(4.0f));  // 4 m by the odometry, in truth 1 m
    anchor.lost();
    anchor.update({C}, at(0.0f), moved(1.0f));
    EXPECT_FALSE(anchor.update({A}, at(2.0f), unused));
    expect_at(anchor.update({A}, at(2.0f), unused), at(2.0f));
    // Now B, where the robot is at 1 m. B's own place is 3 m off, A's is not.
    EXPECT_FALSE(anchor.update({B}, at(1.0f), unused));
    expect_at(anchor.update({B}, at(1.1f), moved(0.1f)), at(2.1f));
    expect_at(anchor.update({B}, at(2.0f), unused), at(3.0f));
}

TEST(MapAnchor, DoesNotTakeANewMapForADeletedOneAtTheSameAddress)
{
    MapAnchor anchor;
    anchor.update({A}, at(0.0f), unused);
    anchor.lost();
    anchor.update({B}, at(0.0f), moved(9.0f));
    anchor.update({A}, at(1.0f), unused);
    anchor.update({A}, at(1.0f), unused);  // merged, and ORB-SLAM3 deletes B
    anchor.lost();
    expect_at(anchor.update({B}, at(0.0f), moved(0.5f)), at(1.5f));
}
