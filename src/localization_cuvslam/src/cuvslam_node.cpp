// Stereo visual odometry on NVIDIA cuVSLAM. Publishes what orbslam3_rgbd_node publishes: /odom_slam (map -> base_link) and, for offline video only, the same as TF.

#include <array>
#include <chrono>
#include <memory>
#include <string>

#include <cuvslam/cuvslam2.h>
#include <cv_bridge/cv_bridge.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "stereo_rules.hpp"

namespace localization_cuvslam
{

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

class CuvslamNode : public rclcpp::Node
{
public:
  CuvslamNode()
  : Node("cuvslam_node"),
    max_speed_(declare_parameter("max_speed", 1.0)),
    max_turn_rate_(declare_parameter("max_turn_rate", 3.0)),
    publish_tf_(declare_parameter("publish_tf", false)),
    map_frame_(declare_parameter("map_frame", "map")),
    base_frame_(declare_parameter("base_frame", "base_link")),
    odom_frame_(declare_parameter("odom_frame", "odom")),
    unseen_(max_speed_, max_turn_rate_),
    tf_buffer_(get_clock()),
    tf_listener_(std::make_unique<tf2_ros::TransformListener>(tf_buffer_)),
    tf_broadcaster_(this)
  {
    cuvslam::WarmUpGPU();  // fails here, not at the first picture, when CUDA does not work
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom_slam", 10);
    const char * sides[] = {"left", "right"};
    for (int i : {0, 1}) {
      const std::string side = sides[i];
      const auto image_topic = declare_parameter(side + "_image_topic", "/stereo/" + side + "/image_rect");
      const auto info_topic = declare_parameter(side + "_camera_info_topic", "/stereo/" + side + "/camera_info");
      image_sub_[i].subscribe(this, image_topic, rmw_qos_profile_sensor_data);
      info_sub_[i] = create_subscription<CameraInfo>(info_topic, rclcpp::SensorDataQoS(),
          [this, i](CameraInfo::ConstSharedPtr info) {info_[i] = info;});
    }
    sync_.connectInput(image_sub_[0], image_sub_[1]);
    sync_.registerCallback(&CuvslamNode::track, this);
    stats_timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {
          RCLCPP_INFO(get_logger(), "cuVSLAM stats | pairs: %lu  poses: %lu", pairs_, poses_);
        });
  }

private:
  /// Sets the tracker up from the first camera_info pair and the camera's place on the robot. False: not everything is there yet.
  bool start(const std::string & optical_frame)
  {
    if (!info_[0] || !info_[1]) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for both camera_info topics");
      return false;
    }
    // Gone after the first start: the clock went back
    if (!tf_listener_) {tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buffer_);}
    try {
      optical_from_base_ = tf2::transformToEigen(
        tf_buffer_.lookupTransform(optical_frame, base_frame_, tf2::TimePointZero));
      pair_ = stereo_pair(*info_[0], *info_[1]);
    } catch (const std::exception & e) {  // tf2::TransformException or std::invalid_argument
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cannot start yet: %s", e.what());
      return false;
    }
    const auto camera = [this](const Intrinsics & k, double x) {
        cuvslam::Camera c;
        c.size = {pair_.width, pair_.height};
        c.focal = {static_cast<float>(k.fx), static_cast<float>(k.fy)};
        c.principal = {static_cast<float>(k.cx), static_cast<float>(k.cy)};
        c.rig_from_camera.translation = {static_cast<float>(x), 0.0f, 0.0f};
        return c;
      };
    auto config = cuvslam::Odometry::GetDefaultConfig();
    config.rectified_stereo_camera = true;
    odometry_ = std::make_unique<cuvslam::Odometry>(
      cuvslam::Rig{{camera(pair_.left, 0.0), camera(pair_.right, pair_.baseline)}, {}}, config);
    place_.reset();  // a new map: levelled again at its first pose
    // The camera is fixed to the robot and its intrinsics do not change: stop listening.
    info_sub_[0].reset();
    info_sub_[1].reset();
    RCLCPP_INFO(get_logger(), "Tracking %dx%d, fx %.2f, baseline %.4f m",
      pair_.width, pair_.height, pair_.left.fx, pair_.baseline);
    return true;
  }

  /// The picture in grey and without gaps between its rows, as cuVSLAM reads it. No copy if it already is.
  static cv_bridge::CvImageConstPtr grey(const Image::ConstSharedPtr & msg)
  {
    auto picture = cv_bridge::toCvShare(msg, "mono8");
    if (!picture->image.isContinuous()) {
      picture = std::make_shared<cv_bridge::CvImage>(picture->header, picture->encoding, picture->image.clone());
    }
    return picture;
  }

  static cuvslam::Image view(const cv_bridge::CvImage & picture, uint32_t camera)
  {
    cuvslam::Image out;
    out.pixels = picture.image.data;
    out.width = picture.image.cols;
    out.height = picture.image.rows;
    out.pitch = static_cast<int32_t>(picture.image.step);
    out.encoding = cuvslam::Image::Encoding::MONO;
    out.data_type = cuvslam::Image::DataType::UINT8;
    out.is_gpu_mem = false;
    out.timestamp_ns = rclcpp::Time(picture.header.stamp).nanoseconds();
    out.camera_index = camera;
    return out;
  }

  void track(const Image::ConstSharedPtr & left, const Image::ConstSharedPtr & right)
  {
    ++pairs_;
    const rclcpp::Time stamp = left->header.stamp;
    if (stamp.nanoseconds() == last_stamp_) {return;}  // the same pictures once more
    if (odometry_ && stamp.nanoseconds() < last_stamp_) {
      RCLCPP_WARN(get_logger(), "The stamps went back: starting again with a new map");
      odometry_.reset();
      unseen_ = UnseenMotion(max_speed_, max_turn_rate_);
    }
    if (!odometry_ && !start(left->header.frame_id)) {return;}
    last_stamp_ = stamp.nanoseconds();

    std::optional<cuvslam::PoseWithCovariance> found;
    std::array<cv_bridge::CvImageConstPtr, 2> pair;
    try {
      pair = {grey(left), grey(right)};
      found = odometry_->Track({view(*pair[0], 0), view(*pair[1], 1)}).world_from_rig;
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cuVSLAM refused the pictures: %s", e.what());
    }
    // cuvslam2.h does not say whether the pixels are still read after Track(), so a pair lives until the next one is done.
    last_pair_ = std::move(pair);
    const bool tracked = found && is_new_pose(found->covariance_xyz_rpy);
    Eigen::Isometry3d start_from_optical = Eigen::Isometry3d::Identity();
    if (tracked) {
      const auto & t = found->pose.translation;
      const auto & q = found->pose.rotation;  // x, y, z, w
      start_from_optical.translation() << t[0], t[1], t[2];
      start_from_optical.linear() = Eigen::Quaterniond(q[3], q[0], q[1], q[2]).normalized().toRotationMatrix();
    }
    switch (unseen_.update(stamp.seconds(), tracked, start_from_optical)) {
      case Tracking::kLost:
        if (!lost_ && poses_ > 0) {
          RCLCPP_WARN(get_logger(), "Tracking LOST: no pose is published until it is back");
        }
        lost_ = true;
        return;
      case Tracking::kResumed:
        RCLCPP_WARN(get_logger(), "Tracking again, from the last pose. Up to %.2f m were not seen; the covariance says so from now on",
          unseen_.metres());
        break;
      case Tracking::kJumped:
        RCLCPP_WARN(get_logger(), "The pose JUMPED: faster than max_speed or max_turn_rate. The covariance now allows for %.2f m and %.2f rad",
          unseen_.metres(), unseen_.radians());
        break;
      case Tracking::kGood:
        break;
    }
    lost_ = false;
    ++poses_;
    const auto pose = map_from_base(start_from_optical, optical_from_base_);
    if (!place_) {
      level_map(pose, stamp);
    }
    publish(stamp, *place_ * pose);
  }

  /// The map frame is level like odom, even if the robot leans at the first picture
  void level_map(const Eigen::Isometry3d & pose, const rclcpp::Time & stamp)
  {
    place_ = Eigen::Isometry3d::Identity();
    try {
      // Whoever publishes map -> base_link here has no odom to wait for
      const auto wait = std::chrono::milliseconds(publish_tf_ ? 0 : 500);
      const auto odom_from_base = tf2::transformToEigen(
        tf_buffer_.lookupTransform(odom_frame_, base_frame_, stamp, wait));
      place_ = level_place(pose, odom_from_base);
      const Eigen::Vector3d up = odom_from_base.linear().row(2);  // z of odom in base_link
      RCLCPP_INFO(get_logger(), "The map starts level: the robot leans %.1f degrees at the first picture",
        std::atan2(up.head<2>().norm(), up.z()) * 180.0 / M_PI);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "The map starts along the camera and leans as the robot does now, no odometry (%s)", e.what());
    }
    tf_listener_.reset();  // nothing else is looked up
  }

  void publish(const rclcpp::Time & stamp, const Eigen::Isometry3d & map_from_base)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = map_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose = tf2::toMsg(map_from_base);
    // The values of the ORB-SLAM3 node, plus what may have happened unseen. No twist, as there.
    const double position = 0.05 + unseen_.metres() * unseen_.metres();
    auto & c = odom.pose.covariance;
    c[0] = c[7] = c[14] = position;
    c[21] = c[28] = 0.1;
    c[35] = 0.1 + unseen_.radians() * unseen_.radians();
    odom_pub_->publish(odom);
    if (publish_tf_) {
      auto tf = tf2::eigenToTransform(map_from_base);
      tf.header = odom.header;
      tf.child_frame_id = base_frame_;
      tf_broadcaster_.sendTransform(tf);
    }
  }

  const double max_speed_, max_turn_rate_;
  const bool publish_tf_;
  const std::string map_frame_, base_frame_, odom_frame_;
  std::optional<Eigen::Isometry3d> place_;  // of the map, set at the first pose

  std::unique_ptr<cuvslam::Odometry> odometry_;
  StereoPair pair_;
  Eigen::Isometry3d optical_from_base_;
  UnseenMotion unseen_;
  std::array<cv_bridge::CvImageConstPtr, 2> last_pair_;
  int64_t last_stamp_ = 0;
  uint64_t pairs_ = 0, poses_ = 0;
  bool lost_ = false;

  tf2_ros::Buffer tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  CameraInfo::ConstSharedPtr info_[2];
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_[2];
  message_filters::Subscriber<Image> image_sub_[2];
  message_filters::Synchronizer<message_filters::sync_policies::ExactTime<Image, Image>> sync_{5};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
};

}  // namespace localization_cuvslam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<localization_cuvslam::CuvslamNode>());
  rclcpp::shutdown();
  return 0;
}
