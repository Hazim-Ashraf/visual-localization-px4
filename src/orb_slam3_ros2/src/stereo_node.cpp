// Stereo ORB-SLAM3 wrapper for the x500_stereo PX4 vehicle.
//
// Feeds the left/right Gazebo camera stream to ORB_SLAM3::System::TrackStereo
// and publishes the vehicle's base_link pose (not the camera pose) in
// ORB-SLAM3's arbitrary map frame on ~pose_topic, plus a running ~initialized
// bool that mirrors the tracker's state so trajectory_recorder only records
// once tracking is actually OK.
//
// TrackStereo returns Tcw (world-to-camera, ORB-SLAM3's own convention).
// Twc = Tcw.inverse() is therefore the camera's pose in ORB's map frame. That
// still isn't base_link: the camera's *rendered pixel frame* (X-right,
// Y-down, Z-forward-into-scene, i.e. the standard ROS "optical" convention)
// is rotated relative to its own link, which model.sdf/URDF give a zero
// rotation relative to base_link. This was confirmed empirically (captured a
// frame and matched a landmark's position against its known world offset)
// rather than assumed: Gazebo's camera looks along the link's local +X, with
// image-right = link -Y and image-down = link -Z. kBaseToOpticalRotation
// below is exactly that fixed rotation; kBaseToCameraTranslation is the
// left-camera offset from src/uav_description/urdf/x500_stereo.urdf.xacro
// and src/px4-gazebo-models/models/x500_stereo/model.sdf (must match if
// either changes).
#include <chrono>
#include <memory>

#include <Eigen/Geometry>
#include <System.h>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace {

const char* TrackingStateName(int state) {
  switch (state) {
    case ORB_SLAM3::Tracking::SYSTEM_NOT_READY: return "SYSTEM_NOT_READY";
    case ORB_SLAM3::Tracking::NO_IMAGES_YET: return "NO_IMAGES_YET";
    case ORB_SLAM3::Tracking::NOT_INITIALIZED: return "NOT_INITIALIZED";
    case ORB_SLAM3::Tracking::OK: return "OK";
    case ORB_SLAM3::Tracking::RECENTLY_LOST: return "RECENTLY_LOST";
    case ORB_SLAM3::Tracking::LOST: return "LOST";
    case ORB_SLAM3::Tracking::OK_KLT: return "OK_KLT";
    default: return "UNKNOWN";
  }
}

// This must map optical-frame basis vectors to base-frame ones (R * v_optical =
// v_base), per the empirical mapping in the file comment above: image-right
// (X_optical) -> -Y_base, image-down (Y_optical) -> -Z_base, forward (Z_optical)
// -> +X_base. Writing that out by column (R * e_j = column j) gives the matrix
// below. An earlier version of this function had it transposed -- R*e1 came out
// to +Z_base instead of -Y_base -- which doesn't corrupt the *shape* of the
// tracked trajectory (it's a single fixed rotation applied to every frame, so a
// whole-trajectory Kabsch/Umeyama alignment against ground truth absorbs it and
// still reports centimeter-level RMSE) but does mean the raw published
// /orb_slam3/pose orientation wasn't the true base_link orientation. Confirmed
// two ways: this derivation from the comment's own empirical mapping, and
// independently by Kabsch-fitting a real recorded trajectory, whose best-fit
// rotation matched this exact matrix (not its transpose) to within ~1 degree.
Eigen::Quaternionf BaseToOpticalRotation() {
  Eigen::Matrix3f r;
  r << 0.f, 0.f, 1.f,
       -1.f, 0.f, 0.f,
       0.f, -1.f, 0.f;
  return Eigen::Quaternionf(r);
}

}  // namespace

class StereoSlamNode : public rclcpp::Node {
 public:
  StereoSlamNode() : Node("orb_slam3_stereo") {
    const std::string voc_path =
        declare_parameter<std::string>("voc_path", ORB_SLAM3_ROOT_DIR "/Vocabulary/ORBvoc.txt");
    const std::string settings_path = declare_parameter<std::string>("settings_path", "");
    const std::string left_topic =
        declare_parameter<std::string>("left_topic", "/x500_stereo/left/image");
    const std::string right_topic =
        declare_parameter<std::string>("right_topic", "/x500_stereo/right/image");
    const std::string pose_topic = declare_parameter<std::string>("pose_topic", "/orb_slam3/pose");
    const std::string initialized_topic =
        declare_parameter<std::string>("initialized_topic", "/orb_slam3/initialized");
    const std::string debug_image_topic =
        declare_parameter<std::string>("debug_image_topic", "/orb_slam3/tracking_image");
    const std::string stats_topic = declare_parameter<std::string>("stats_topic", "/orb_slam3/stats");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    const bool use_viewer = declare_parameter<bool>("use_viewer", true);
    const std::vector<double> base_to_cam_xyz =
        declare_parameter<std::vector<double>>("base_to_cam_xyz", {0.12, 0.06, -0.03});

    if (settings_path.empty()) {
      throw std::runtime_error("The 'settings_path' parameter is required (ORB-SLAM3 calibration YAML).");
    }
    if (base_to_cam_xyz.size() != 3) {
      throw std::runtime_error("'base_to_cam_xyz' must have exactly 3 elements [x, y, z].");
    }

    Eigen::Vector3f t_base_cam(static_cast<float>(base_to_cam_xyz[0]),
                               static_cast<float>(base_to_cam_xyz[1]),
                               static_cast<float>(base_to_cam_xyz[2]));
    cam_in_base_ = Sophus::SE3f(BaseToOpticalRotation(), t_base_cam);

    RCLCPP_INFO(get_logger(), "Loading ORB-SLAM3 vocabulary from %s", voc_path.c_str());
    slam_ = std::make_unique<ORB_SLAM3::System>(voc_path, settings_path, ORB_SLAM3::System::STEREO,
                                                 use_viewer);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic, 10);
    initialized_pub_ = create_publisher<std_msgs::msg::Bool>(initialized_topic, 10);
    debug_image_pub_ = create_publisher<sensor_msgs::msg::Image>(debug_image_topic, 1);
    stats_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(stats_topic, 10);

    left_sub_.subscribe(this, left_topic, rclcpp::SensorDataQoS().get_rmw_qos_profile());
    right_sub_.subscribe(this, right_topic, rclcpp::SensorDataQoS().get_rmw_qos_profile());
    sync_ = std::make_shared<Synchronizer>(SyncPolicy(10), left_sub_, right_sub_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.02));
    sync_->registerCallback(std::bind(&StereoSlamNode::OnStereoPair, this,
                                       std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_logger(), "Waiting for synchronized frames on %s and %s", left_topic.c_str(),
                right_topic.c_str());
  }

  ~StereoSlamNode() override {
    if (slam_) {
      slam_->Shutdown();
    }
  }

 private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image,
                                                                       sensor_msgs::msg::Image>;
  using Synchronizer = message_filters::Synchronizer<SyncPolicy>;

  void OnStereoPair(const sensor_msgs::msg::Image::ConstSharedPtr& left_msg,
                     const sensor_msgs::msg::Image::ConstSharedPtr& right_msg) {
    cv::Mat left_image, right_image;
    try {
      left_image = cv_bridge::toCvShare(left_msg, "mono8")->image;
      right_image = cv_bridge::toCvShare(right_msg, "mono8")->image;
    } catch (const cv_bridge::Exception& e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge conversion failed: %s", e.what());
      return;
    }

    const double timestamp = rclcpp::Time(left_msg->header.stamp).seconds();
    const auto track_start = std::chrono::steady_clock::now();
    const Sophus::SE3f Tcw = slam_->TrackStereo(left_image, right_image, timestamp);
    const double track_time_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - track_start).count();
    const int state = slam_->GetTrackingState();

    std_msgs::msg::Bool initialized_msg;
    initialized_msg.data = (state == ORB_SLAM3::Tracking::OK);
    initialized_pub_->publish(initialized_msg);

    // keypoints = everything currently tracked in the last frame; a keypoint counts
    // toward "mapped" only once it's backed by a triangulated 3D MapPoint (green in
    // the debug image below). Stereo init needs a healthy mapped count, not just a
    // healthy keypoint count -- flat, untextured surfaces detect corners fine but
    // rarely enough of them stereo-match with valid depth to become MapPoints.
    const std::vector<cv::KeyPoint> keypoints = slam_->GetTrackedKeyPointsUn();
    const std::vector<ORB_SLAM3::MapPoint*> map_points = slam_->GetTrackedMapPoints();
    const size_t n = std::min(keypoints.size(), map_points.size());
    size_t mapped_count = 0;
    for (size_t i = 0; i < n; ++i) {
      if (map_points[i]) {
        ++mapped_count;
      }
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                          "Tracking state=%s, keypoints=%zu, mapped=%zu, track_time_ms=%.2f",
                          TrackingStateName(state), n, mapped_count, track_time_ms);

    // [keypoint_count, mapped_count, track_time_ms] -- published every frame (not just
    // once initialized) so trajectory_recorder/offline_evaluator can plot feature counts
    // and per-frame compute cost even across LOST/RECENTLY_LOST stretches, not only the
    // tracked-pose portion of a run.
    std_msgs::msg::Float64MultiArray stats_msg;
    stats_msg.data = {static_cast<double>(n), static_cast<double>(mapped_count), track_time_ms};
    stats_pub_->publish(stats_msg);

    // Mirrors ORB-SLAM3's own FrameDrawer convention (unavailable here since the
    // vendored library has no Pangolin viewer): green = feature backed by a
    // triangulated MapPoint, blue = detected but not yet part of the map. Only
    // draws while someone's actually subscribed, since this runs at camera rate.
    if (debug_image_pub_->get_subscription_count() > 0) {
      cv::Mat debug_image;
      cv::cvtColor(left_image, debug_image, cv::COLOR_GRAY2BGR);
      for (size_t i = 0; i < n; ++i) {
        const cv::Scalar color = map_points[i] ? cv::Scalar(0, 255, 0) : cv::Scalar(255, 0, 0);
        cv::circle(debug_image, keypoints[i].pt, 3, color, -1);
      }
      auto debug_msg = cv_bridge::CvImage(left_msg->header, "bgr8", debug_image).toImageMsg();
      debug_image_pub_->publish(*debug_msg);
    }

    if (!initialized_msg.data) {
      return;
    }

    const Sophus::SE3f Twc = Tcw.inverse();
    const Sophus::SE3f world_base = Twc * cam_in_base_.inverse();
    const Eigen::Vector3f t = world_base.translation();
    const Eigen::Quaternionf q = world_base.unit_quaternion();

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = left_msg->header.stamp;
    pose_msg.header.frame_id = frame_id_;
    pose_msg.pose.position.x = t.x();
    pose_msg.pose.position.y = t.y();
    pose_msg.pose.position.z = t.z();
    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();
    pose_pub_->publish(pose_msg);
  }

  std::unique_ptr<ORB_SLAM3::System> slam_;
  Sophus::SE3f cam_in_base_;
  std::string frame_id_;

  message_filters::Subscriber<sensor_msgs::msg::Image> left_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Image> right_sub_;
  std::shared_ptr<Synchronizer> sync_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr initialized_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr stats_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<StereoSlamNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("orb_slam3_stereo"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
