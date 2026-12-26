// Keeps the published pose in one frame while ORB-SLAM3 goes through several maps.
// Free of ROS and of ORB-SLAM3, so that it can be tested on its own.
#pragma once

#include <map>
#include <optional>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

/// When ORB-SLAM3 gives up a lost track it starts a new map with its own origin.
/// When it recognises an older place it merges the maps, and from then on its
/// poses are in the frame of the map that has this place. So every map gets its
/// own place in the map frame. The first map is the map frame.
class MapAnchor
{
public:
    /// ORB-SLAM3 has given up: its next pose is in a new map.
    void lost() {lost_ = true;}

    /// @param maps    the maps of the tracked points, not empty; compared, never read
    /// @param pose    base_link in ORB-SLAM3's current map
    /// @param motion  gives the motion of the robot since the last returned pose;
    ///                called only when ORB-SLAM3 cannot know it
    /// @return base_link in the map frame. Nothing for the picture in which a merge
    ///         shows: its pose may be from before the merge.
    template<typename Motion>
    std::optional<Eigen::Isometry3f> update(
        const std::vector<const void *> & maps, const Eigen::Isometry3f & pose, Motion && motion)
    {
        if (lost_) {
            current_ = maps.front();
            ++count_;
            places_[current_] = {count_, count_ == 1 ? Eigen::Isometry3f::Identity()
                                                     : last_ * motion() * pose.inverse()};
            lost_ = merged_ = false;
        } else if (merged_) {
            merged_ = false;
            if (places_[current_].number > left_) {  // the older place is the better known one
                places_[current_] = {left_, last_ * motion() * pose.inverse()};
            }
        } else {
            for (const void * map : maps) {
                // One point of another map is enough: ORB-SLAM3 moves the points of
                // the map it leaves in two steps, seconds apart.
                if (map != current_ && places_.count(map)) {
                    left_ = places_.extract(current_).mapped().number;
                    current_ = map;
                    merged_ = true;
                    return std::nullopt;
                }
            }
        }
        last_ = places_[current_].pose * pose;
        return last_;
    }

private:
    struct Place
    {
        int number = 0;  // 1 = the first map
        Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
    };
    std::map<const void *, Place> places_;  // without the maps that are gone
    const void * current_ = nullptr;
    int count_ = 0;
    int left_ = 0;         // number of the map that was left in the last merge
    bool lost_ = true;
    bool merged_ = false;  // in the last picture
    Eigen::Isometry3f last_ = Eigen::Isometry3f::Identity();
};
