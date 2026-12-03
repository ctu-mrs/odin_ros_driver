/**
 * cloud_deskew_node
 *
 * Motion-compensates (deskews) the raw dToF point cloud (odin1/cloud_raw).
 *
 * The raw cloud is captured row-group by row-group over the whole frame period, but it is
 * published with a single timestamp. Every point carries an "offset_time" field [s] relative
 * to the header stamp. This node buffers the high-rate odometry (odom -> body, ~100 Hz),
 * interpolates the body pose at each point's own acquisition time and transforms the points:
 *
 *   p_odom = T_odom_body(t_i) * T_body_lidar * p_lidar,     t_i = stamp + time_offset + offset_time_i
 *
 * Output modes (parameter "output_mode"):
 *   "odom"  : cloud expressed in the odometry frame (like cloud_slam). Independent of TF timing.
 *   "lidar" : cloud expressed in the lidar frame at the reference time (stamp + time_offset),
 *             i.e. p_ref = T_ref^-1 * T_i * p_lidar. Consumers still need TF at the stamp.
 *
 * Since odometry arrives with latency (~0.2 s), clouds are queued until odometry covering the
 * whole frame is available, or dropped after "max_wait".
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <Eigen/Geometry>

#include <cmath>
#include <cstring>
#include <deque>
#include <limits>
#include <optional>
#include <string>

namespace odin_ros_driver
{

/* helpers //{ */

namespace
{

int64_t toNs(const builtin_interfaces::msg::Time& t) {
  return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
}

builtin_interfaces::msg::Time fromNs(int64_t ns) {
  builtin_interfaces::msg::Time t;
  t.sec     = static_cast<int32_t>(ns / 1000000000LL);
  t.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  return t;
}

// returns the byte offset of a FLOAT32 field, or -1 if it does not exist / has a different type
int floatFieldOffset(const sensor_msgs::msg::PointCloud2& cloud, const std::string& name) {
  for (const auto& f : cloud.fields) {
    if (f.name == name) {
      return f.datatype == sensor_msgs::msg::PointField::FLOAT32 ? static_cast<int>(f.offset) : -1;
    }
  }
  return -1;
}

}  // namespace

//}

class CloudDeskewNode : public rclcpp::Node {
public:
  explicit CloudDeskewNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  struct PoseStamped
  {
    int64_t            t_ns;
    Eigen::Vector3d    p;
    Eigen::Quaterniond q;
  };

  struct PendingCloud
  {
    sensor_msgs::msg::PointCloud2::ConstSharedPtr msg;
    int64_t                                       t_start_ns;  // stamp + time_offset
    int64_t                                       t_end_ns;    // t_start + max(offset_time)
    rclcpp::Time                                  arrival;
  };

  void callbackOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void callbackCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  void processQueue();
  bool deskew(const PendingCloud& pending);

  std::optional<Eigen::Isometry3d> interpolate(int64_t t_ns) const;
  std::optional<Eigen::Isometry3d> getBodyToLidar(const std::string& lidar_frame);

  // parameters
  std::string output_mode_;
  double      time_offset_;
  double      max_wait_;
  double      odom_buffer_duration_;
  double      max_odom_gap_;
  bool        remove_invalid_;

  // state
  std::deque<PoseStamped>  odom_buffer_;
  std::deque<PendingCloud> cloud_queue_;
  std::string              odom_frame_;
  std::string              body_frame_;

  std::optional<Eigen::Isometry3d> T_body_lidar_;
  std::string                      T_body_lidar_child_;

  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr       sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr    pub_cloud_;
};

/* CloudDeskewNode() //{ */

CloudDeskewNode::CloudDeskewNode(const rclcpp::NodeOptions& options) : rclcpp::Node("cloud_deskew", options) {

  const auto cloud_in_topic  = declare_parameter<std::string>("cloud_in_topic", "odin1/cloud_raw");
  const auto odom_topic      = declare_parameter<std::string>("odom_topic", "odin1/odometry_highfreq");
  const auto cloud_out_topic = declare_parameter<std::string>("cloud_out_topic", "odin1/cloud_deskewed");

  output_mode_          = declare_parameter<std::string>("output_mode", "odom");  // "odom" or "lidar"
  time_offset_          = declare_parameter<double>("time_offset", 0.0);          // [s] added to the cloud stamp
  max_wait_             = declare_parameter<double>("max_wait", 0.5);             // [s] max wait for odometry
  odom_buffer_duration_ = declare_parameter<double>("odom_buffer_duration", 2.0);  // [s]
  max_odom_gap_         = declare_parameter<double>("max_odom_gap", 0.15);         // [s] max gap to interpolate over
  remove_invalid_       = declare_parameter<bool>("remove_invalid", true);         // drop zero (low-confidence) points

  if (output_mode_ != "odom" && output_mode_ != "lidar") {
    RCLCPP_WARN(get_logger(), "Unknown output_mode '%s', falling back to 'odom'", output_mode_.c_str());
    output_mode_ = "odom";
  }

  tf_buffer_   = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // the driver publishes odometry_highfreq with depth 1 and processes callbacks in bursts,
  // keep a deep queue so that no samples are lost
  sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic, rclcpp::QoS(200),
                                                           std::bind(&CloudDeskewNode::callbackOdometry, this, std::placeholders::_1));

  sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(cloud_in_topic, rclcpp::QoS(5),
                                                                  std::bind(&CloudDeskewNode::callbackCloud, this, std::placeholders::_1));

  pub_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(cloud_out_topic, rclcpp::QoS(5));

  RCLCPP_INFO_STREAM(get_logger(), "cloud_deskew initialized"
                                       << "\n  cloud_in_topic:  " << sub_cloud_->get_topic_name()
                                       << "\n  odom_topic:      " << sub_odom_->get_topic_name()
                                       << "\n  cloud_out_topic: " << pub_cloud_->get_topic_name()
                                       << "\n  output_mode:     " << output_mode_
                                       << "\n  time_offset:     " << time_offset_ << " s");
}

//}

/* callbackOdometry() //{ */

void CloudDeskewNode::callbackOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {

  PoseStamped pose;
  pose.t_ns = toNs(msg->header.stamp);
  pose.p    = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
  pose.q    = Eigen::Quaterniond(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
                                 msg->pose.pose.orientation.z)
               .normalized();

  if (!odom_buffer_.empty()) {

    const int64_t last = odom_buffer_.back().t_ns;

    // time jumped backwards (bag loop, driver restart) -> start over
    if (pose.t_ns < last - static_cast<int64_t>(1e9)) {
      RCLCPP_WARN(get_logger(), "Odometry time jumped backwards, clearing buffers");
      odom_buffer_.clear();
      cloud_queue_.clear();
    } else if (pose.t_ns <= last) {
      return;  // duplicate / out of order sample
    }
  }

  odom_frame_ = msg->header.frame_id;
  body_frame_ = msg->child_frame_id;

  odom_buffer_.push_back(pose);

  const int64_t keep_from = pose.t_ns - static_cast<int64_t>(odom_buffer_duration_ * 1e9);
  while (odom_buffer_.size() > 2 && odom_buffer_.front().t_ns < keep_from) {
    odom_buffer_.pop_front();
  }

  processQueue();
}

//}

/* callbackCloud() //{ */

void CloudDeskewNode::callbackCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {

  const int off_x = floatFieldOffset(*msg, "x");
  const int off_y = floatFieldOffset(*msg, "y");
  const int off_z = floatFieldOffset(*msg, "z");

  if (off_x < 0 || off_y < 0 || off_z < 0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cloud is missing FLOAT32 x/y/z fields, ignoring");
    return;
  }

  // find the acquisition time span of the frame
  float      max_offset = 0.0f;
  const int  off_t      = floatFieldOffset(*msg, "offset_time");
  const auto n_points   = static_cast<size_t>(msg->width) * msg->height;

  if (off_t >= 0) {
    for (size_t i = 0; i < n_points; i++) {
      float dt;
      std::memcpy(&dt, &msg->data[i * msg->point_step + off_t], sizeof(float));
      if (std::isfinite(dt) && dt > max_offset) {
        max_offset = dt;
      }
    }
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cloud has no 'offset_time' field, only the frame pose will be compensated");
  }

  if (max_offset <= 0.0f) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "All 'offset_time' values are zero (dtof subframe ODR not reported by the device?), deskewing is not possible, "
                         "only the frame pose will be compensated");
  }

  PendingCloud pending;
  pending.msg        = msg;
  pending.t_start_ns = toNs(msg->header.stamp) + static_cast<int64_t>(time_offset_ * 1e9);
  pending.t_end_ns   = pending.t_start_ns + static_cast<int64_t>(static_cast<double>(max_offset) * 1e9);
  pending.arrival    = now();

  cloud_queue_.push_back(pending);

  // keep the queue bounded
  while (cloud_queue_.size() > 20) {
    cloud_queue_.pop_front();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Cloud queue overflow, dropping the oldest cloud");
  }

  processQueue();
}

//}

/* processQueue() //{ */

void CloudDeskewNode::processQueue() {

  while (!cloud_queue_.empty()) {

    const PendingCloud& pending = cloud_queue_.front();

    const bool odom_ready = !odom_buffer_.empty() && odom_buffer_.back().t_ns >= pending.t_end_ns;

    if (odom_ready) {

      if (odom_buffer_.front().t_ns > pending.t_start_ns) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Cloud is older than the odometry buffer (%.3f s), dropping. Increase odom_buffer_duration?",
                             (odom_buffer_.front().t_ns - pending.t_start_ns) * 1e-9);
      } else {
        deskew(pending);
      }

      cloud_queue_.pop_front();
      continue;
    }

    if ((now() - pending.arrival).seconds() > max_wait_) {
      const double lag = odom_buffer_.empty() ? std::numeric_limits<double>::infinity() : (pending.t_end_ns - odom_buffer_.back().t_ns) * 1e-9;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Odometry did not arrive within %.2f s for a cloud (odometry is %.3f s behind the end of the frame), dropping",
                           max_wait_, lag);
      cloud_queue_.pop_front();
      continue;
    }

    // clouds are in time order, the next ones cannot be ready either
    break;
  }
}

//}

/* interpolate() //{ */

// T_odom_body at time t_ns
std::optional<Eigen::Isometry3d> CloudDeskewNode::interpolate(int64_t t_ns) const {

  if (odom_buffer_.empty() || t_ns < odom_buffer_.front().t_ns || t_ns > odom_buffer_.back().t_ns) {
    return std::nullopt;
  }

  // first sample with t >= t_ns
  auto it = std::lower_bound(odom_buffer_.begin(), odom_buffer_.end(), t_ns, [](const PoseStamped& p, int64_t t) { return p.t_ns < t; });

  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();

  if (it->t_ns == t_ns || it == odom_buffer_.begin()) {
    T.linear()      = it->q.toRotationMatrix();
    T.translation() = it->p;
    return T;
  }

  const auto& b = *it;
  const auto& a = *std::prev(it);

  if ((b.t_ns - a.t_ns) * 1e-9 > max_odom_gap_) {
    return std::nullopt;
  }

  const double w = static_cast<double>(t_ns - a.t_ns) / static_cast<double>(b.t_ns - a.t_ns);

  T.linear()      = a.q.slerp(w, b.q).toRotationMatrix();
  T.translation() = (1.0 - w) * a.p + w * b.p;

  return T;
}

//}

/* getBodyToLidar() //{ */

std::optional<Eigen::Isometry3d> CloudDeskewNode::getBodyToLidar(const std::string& lidar_frame) {

  if (T_body_lidar_ && T_body_lidar_child_ == lidar_frame) {
    return T_body_lidar_;
  }

  try {
    const auto tf = tf_buffer_->lookupTransform(body_frame_, lidar_frame, tf2::TimePointZero);

    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation()     = Eigen::Vector3d(tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
    T.linear() =
        Eigen::Quaterniond(tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z).normalized().toRotationMatrix();

    T_body_lidar_       = T;
    T_body_lidar_child_ = lidar_frame;

    RCLCPP_INFO_STREAM(get_logger(), "Got extrinsics " << body_frame_ << " -> " << lidar_frame << ": t = [" << T.translation().transpose() << "]");

    return T_body_lidar_;
  }
  catch (const tf2::TransformException& ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for extrinsics %s -> %s: %s", body_frame_.c_str(), lidar_frame.c_str(), ex.what());
    return std::nullopt;
  }
}

//}

/* deskew() //{ */

bool CloudDeskewNode::deskew(const PendingCloud& pending) {

  const auto& in = *pending.msg;

  const auto T_bl = getBodyToLidar(in.header.frame_id);
  if (!T_bl) {
    return false;
  }

  // reference pose (frame start) of the lidar in the odom frame
  const auto T_ob_ref = interpolate(pending.t_start_ns);
  if (!T_ob_ref) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Could not interpolate the odometry at the cloud stamp (gap too large?), dropping");
    return false;
  }

  const Eigen::Isometry3d T_ol_ref     = *T_ob_ref * *T_bl;
  const Eigen::Isometry3d T_ol_ref_inv = T_ol_ref.inverse();
  const bool              to_odom      = output_mode_ == "odom";

  const int off_x = floatFieldOffset(in, "x");
  const int off_y = floatFieldOffset(in, "y");
  const int off_z = floatFieldOffset(in, "z");
  const int off_t = floatFieldOffset(in, "offset_time");

  const size_t n_points   = static_cast<size_t>(in.width) * in.height;
  const size_t point_step = in.point_step;

  sensor_msgs::msg::PointCloud2 out;
  out.header.frame_id = to_odom ? odom_frame_ : in.header.frame_id;
  out.header.stamp    = fromNs(pending.t_start_ns);
  out.fields          = in.fields;
  out.is_bigendian    = in.is_bigendian;
  out.point_step      = in.point_step;
  out.data.resize(n_points * point_step);

  // offset_time is constant within a row group, so the transform is cached and only
  // re-interpolated when it changes
  float             cached_dt = std::numeric_limits<float>::quiet_NaN();
  Eigen::Isometry3d T_cached  = Eigen::Isometry3d::Identity();  // lidar(t_i) -> output frame
  bool              cached_ok = false;

  size_t n_out          = 0;
  size_t n_failed_poses = 0;

  for (size_t i = 0; i < n_points; i++) {

    const uint8_t* src = &in.data[i * point_step];

    float x, y, z;
    std::memcpy(&x, src + off_x, sizeof(float));
    std::memcpy(&y, src + off_y, sizeof(float));
    std::memcpy(&z, src + off_z, sizeof(float));

    const bool invalid = !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || (x == 0.0f && y == 0.0f && z == 0.0f);

    if (invalid && remove_invalid_) {
      continue;
    }

    uint8_t* dst = &out.data[n_out * point_step];
    std::memcpy(dst, src, point_step);  // copies all the other fields (intensity, confidence, offset_time, ...)
    n_out++;

    if (invalid) {
      const float nan = std::numeric_limits<float>::quiet_NaN();
      std::memcpy(dst + off_x, &nan, sizeof(float));
      std::memcpy(dst + off_y, &nan, sizeof(float));
      std::memcpy(dst + off_z, &nan, sizeof(float));
      continue;
    }

    float dt = 0.0f;
    if (off_t >= 0) {
      std::memcpy(&dt, src + off_t, sizeof(float));
      if (!std::isfinite(dt)) {
        dt = 0.0f;
      }
    }

    if (dt != cached_dt) {
      cached_dt = dt;

      const auto T_ob_i = interpolate(pending.t_start_ns + static_cast<int64_t>(static_cast<double>(dt) * 1e9));
      cached_ok         = T_ob_i.has_value();

      if (cached_ok) {
        const Eigen::Isometry3d T_ol_i = *T_ob_i * *T_bl;
        T_cached                       = to_odom ? T_ol_i : Eigen::Isometry3d(T_ol_ref_inv * T_ol_i);
      }
    }

    Eigen::Vector3d p(x, y, z);

    if (cached_ok) {
      p = T_cached * p;
    } else {
      // should not happen (the whole frame span is covered by the buffer) unless there is a gap in the odometry,
      // fall back to the frame reference pose
      p = to_odom ? Eigen::Vector3d(T_ol_ref * p) : p;
      n_failed_poses++;
    }

    const float px = static_cast<float>(p.x());
    const float py = static_cast<float>(p.y());
    const float pz = static_cast<float>(p.z());
    std::memcpy(dst + off_x, &px, sizeof(float));
    std::memcpy(dst + off_y, &py, sizeof(float));
    std::memcpy(dst + off_z, &pz, sizeof(float));
  }

  out.data.resize(n_out * point_step);

  if (remove_invalid_) {
    out.height   = 1;
    out.width    = static_cast<uint32_t>(n_out);
    out.is_dense = true;
  } else {
    out.height   = in.height;
    out.width    = in.width;
    out.is_dense = false;
  }
  out.row_step = out.width * out.point_step;

  if (n_failed_poses > 0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%zu points could not be deskewed (odometry gap), used the frame pose", n_failed_poses);
  }

  pub_cloud_->publish(std::move(out));

  return true;
}

//}

}  // namespace odin_ros_driver

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<odin_ros_driver::CloudDeskewNode>());
  rclcpp::shutdown();
  return 0;
}
