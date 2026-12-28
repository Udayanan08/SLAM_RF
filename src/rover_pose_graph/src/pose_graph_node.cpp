#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <map>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "rover_pose_graph/pose_graph.hpp"

namespace rover_pose_graph {
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::Vector3;

namespace {
bool validQuaternion(const geometry_msgs::msg::Quaternion& q) {
  const double n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
  return std::isfinite(n) && std::abs(n - 1.0) < 0.1;
}
Rot3 toGtsam(const geometry_msgs::msg::Quaternion& q) {
  return Rot3(gtsam::Quaternion(q.w, q.x, q.y, q.z).normalized());
}
Pose3 toGtsam(const geometry_msgs::msg::Pose& p) {
  return Pose3(toGtsam(p.orientation), gtsam::Point3(p.position.x, p.position.y, p.position.z));
}
Pose3 toGtsam(const geometry_msgs::msg::Transform& t) {
  return Pose3(toGtsam(t.rotation),
               gtsam::Point3(t.translation.x, t.translation.y, t.translation.z));
}
geometry_msgs::msg::Pose toMsg(const Pose3& p) {
  geometry_msgs::msg::Pose m;
  const auto q = p.rotation().toQuaternion();
  m.position.x = p.x(); m.position.y = p.y(); m.position.z = p.z();
  m.orientation.w = q.w(); m.orientation.x = q.x();
  m.orientation.y = q.y(); m.orientation.z = q.z();
  return m;
}
geometry_msgs::msg::Point toMsg(const gtsam::Point3& p) {
  geometry_msgs::msg::Point m;
  m.x = p.x(); m.y = p.y(); m.z = p.z();
  return m;
}
// ROS covariance: (translation, rotation) in the header frame. GTSAM: (rotation, translation) body.
gtsam::Matrix6 swapBlocks(const gtsam::Matrix6& c) {
  gtsam::Matrix6 o;
  o << c.bottomRightCorner<3, 3>(), c.bottomLeftCorner<3, 3>(),
       c.topRightCorner<3, 3>(), c.topLeftCorner<3, 3>();
  return o;
}
gtsam::Matrix6 blockRotation(const Rot3& R) {
  gtsam::Matrix6 B = gtsam::Matrix6::Zero();
  B.topLeftCorner<3, 3>() = R.matrix();
  B.bottomRightCorner<3, 3>() = R.matrix();
  return B;
}
}  // namespace

class PoseGraphNode : public rclcpp::Node {
 public:
  PoseGraphNode()
      : Node("pose_graph"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, false), tf_broadcaster_(*this) {
    // TF arrives through this node's own executor. Every lookup uses a zero timeout, so it never
    // blocks waiting for data and no listener thread is needed.
    tf_buffer_.setUsingDedicatedThread(true);
    map_frame_ = declare_parameter("map_frame", "map");
    odom_frame_ = declare_parameter("odom_frame", "odom");
    base_frame_ = declare_parameter("base_frame", "base_link");
    publish_tf_ = declare_parameter("publish_tf", true);
    tf_tolerance_ = declare_parameter("tf_tolerance", 0.1);
    loadGraph();
    loadSources();

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    pub_path_ = create_publisher<nav_msgs::msg::Path>("~/path", latched);
    pub_nodes_ = create_publisher<geometry_msgs::msg::PoseArray>("~/nodes", latched);
    pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/markers", latched);
    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("~/odometry", 10);

    const auto period = [](double hz) { return std::chrono::duration<double>(1.0 / hz); };
    // rclcpp::create_timer follows ROS time, so bags with use_sim_time work.
    step_timer_ = rclcpp::create_timer(this, get_clock(), period(declare_parameter("update_rate", 20.0)),
                                       [this] { step(); });
    viz_timer_ = rclcpp::create_timer(this, get_clock(), period(declare_parameter("viz_rate", 2.0)),
                                      [this] { publishGraph(); });
    status_timer_ = rclcpp::create_timer(this, get_clock(), period(0.2), [this] { status(); });
  }

 private:
  struct Input {
    std::string name, topic, frame_override;
    bool stamp_on_arrival = false, use_msg_cov = true;
    int id = -1;
    std::optional<Pose3> sensor_T_base;  // fixed mounting, from TF
    std::string cached_frame;
    // gyro integration
    bool gyro = false;
    double bias_time = 0, last_t = -1, bias_start = -1;
    Vector3 bias = Vector3::Zero(), bias_sum = Vector3::Zero(), last_w = Vector3::Zero();
    int bias_n = 0;
    bool bias_ready = false;
    Rot3 R;
    rclcpp::SubscriptionBase::SharedPtr sub;
  };

  void loadGraph() {
    GraphConfig c;
    const std::string mode = declare_parameter("mode", "2d");
    if (mode != "2d" && mode != "3d") throw std::runtime_error("mode must be '2d' or '3d'");
    c.planar = mode == "2d";
    c.node_distance = declare_parameter("node_distance", c.node_distance);
    c.node_angle = declare_parameter("node_angle", c.node_angle);
    c.max_sample_gap = declare_parameter("max_sample_gap", c.max_sample_gap);
    c.source_wait = declare_parameter("source_wait", c.source_wait);
    c.driver_timeout = declare_parameter("driver_timeout", c.driver_timeout);
    c.prior_trans_sigma = declare_parameter("prior_trans_sigma", c.prior_trans_sigma);
    c.prior_rot_sigma = declare_parameter("prior_rot_sigma", c.prior_rot_sigma);
    c.init_source = declare_parameter("init_source", "");
    const auto p = declare_parameter("initial_pose", std::vector<double>(6, 0.0));
    if (p.size() != 6) throw std::runtime_error("initial_pose needs [x, y, z, roll, pitch, yaw]");
    c.initial_pose = Pose3(Rot3::RzRyRx(p[3], p[4], p[5]), gtsam::Point3(p[0], p[1], p[2]));
    init_source_ = c.init_source;
    graph_ = std::make_unique<PoseGraph>(
        c, [this](const std::string& s) { RCLCPP_WARN(get_logger(), "%s", s.c_str()); });
    RCLCPP_INFO(get_logger(), "mode: %s", mode.c_str());
  }

  void loadSources() {
    const auto names = declare_parameter("sources", std::vector<std::string>{});
    bool have_odometry = false, have_init = init_source_.empty();
    for (const auto& n : names) {
      const auto str = [&](const char* k, const std::string& d) { return declare_parameter(n + "." + k, d); };
      const auto num = [&](const char* k, double d) { return declare_parameter(n + "." + k, d); };
      const auto flag = [&](const char* k, bool d) { return declare_parameter(n + "." + k, d); };
      if (!flag("enabled", true)) continue;

      auto in = std::make_shared<Input>();
      in->name = n;
      in->topic = str("topic", "");
      in->frame_override = str("sensor_frame", "");
      in->stamp_on_arrival = flag("stamp_on_arrival", false);
      const std::string type = str("type", "odometry");
      if (in->topic.empty()) throw std::runtime_error("source '" + n + "' has no topic");

      SourceConfig c;
      c.name = n;
      c.robust_k = num("robust_k", 0.0);
      const auto qos = rclcpp::SensorDataQoS().keep_last(200);
      if (type == "odometry") {
        have_odometry = true;
        c.type = SourceType::Odometry;
        c.trans_floor = num("trans_floor", c.trans_floor);
        c.trans_per_m = num("trans_per_m", c.trans_per_m);
        c.trans_per_rad = num("trans_per_rad", c.trans_per_rad);
        c.rot_floor = num("rot_floor", c.rot_floor);
        c.rot_per_m = num("rot_per_m", c.rot_per_m);
        c.rot_per_rad = num("rot_per_rad", c.rot_per_rad);
        c.planar = flag("planar", c.planar);
        c.planar_rot_sigma = num("planar_rot_sigma", c.planar_rot_sigma);
        c.max_speed = num("max_speed", c.max_speed);
        c.max_yaw_rate = num("max_yaw_rate", c.max_yaw_rate);
        in->sub = create_subscription<nav_msgs::msg::Odometry>(
            in->topic, qos, [this, in](nav_msgs::msg::Odometry::ConstSharedPtr m) { onOdometry(*in, *m); });
      } else if (type == "imu") {
        c.type = SourceType::Imu;
        const std::string use = str("use", "orientation");
        if (use != "orientation" && use != "gyro")
          throw std::runtime_error(n + ".use must be 'orientation' or 'gyro'");
        in->gyro = use == "gyro";
        in->bias_time = num("gyro_bias_time", 2.0);
        c.imu_rot_floor = num("rot_floor", c.imu_rot_floor);
        c.imu_rot_drift = num("rot_drift", c.imu_rot_drift);
        c.imu_use_tilt = flag("use_tilt", c.imu_use_tilt) && !in->gyro;
        c.imu_tilt_sigma = num("tilt_sigma", c.imu_tilt_sigma);
        in->sub = create_subscription<sensor_msgs::msg::Imu>(
            in->topic, qos, [this, in](sensor_msgs::msg::Imu::ConstSharedPtr m) { onImu(*in, *m); });
      } else if (type == "pose" || type == "position") {
        c.type = SourceType::Absolute;
        c.position_only = type == "position";
        in->use_msg_cov = flag("use_msg_covariance", true);
        c.abs_trans_sigma = num("trans_sigma", c.abs_trans_sigma);
        c.abs_rot_sigma = num("rot_sigma", c.abs_rot_sigma);
        c.abs_trans_floor = num("trans_floor", c.abs_trans_floor);
        c.abs_rot_floor = num("rot_floor", c.abs_rot_floor);
        const auto lever = declare_parameter(n + ".lever_arm", std::vector<double>(3, 0.0));
        if (lever.size() != 3) throw std::runtime_error(n + ".lever_arm needs [x, y, z]");
        c.lever = gtsam::Point3(lever[0], lever[1], lever[2]);
        in->sub = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            in->topic, qos, [this, in, only = c.position_only](
                geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) { onAbsolute(*in, *m, only); });
        have_init |= n == init_source_;
      } else {
        throw std::runtime_error("source '" + n + "': unknown type '" + type + "'");
      }
      in->id = graph_->addSource(c);
      inputs_.push_back(in);
      RCLCPP_INFO(get_logger(), "source '%s' (%s) <- %s", n.c_str(), type.c_str(), in->topic.c_str());
    }
    if (!have_odometry) throw std::runtime_error("enable at least one source of type 'odometry'");
    if (!have_init)
      throw std::runtime_error("init_source '" + init_source_ + "' is not an enabled pose/position source");
  }

  // -------------------------------------------------------------- inputs

  double stamp(const Input& in, const builtin_interfaces::msg::Time& s) {
    const double now = get_clock()->now().seconds();
    if (in.stamp_on_arrival) return now;
    const double t = rclcpp::Time(s).seconds();
    if (std::abs(now - t) > 1.0)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "'%s' stamps are %.2f s away from this clock. Sync the clocks, or set "
                           "%s.stamp_on_arrival: true", in.name.c_str(), now - t, in.name.c_str());
    return t;
  }

  /// Fixed transform sensor -> base from TF, looked up once. False while it is not available.
  bool mounting(Input& in, const std::string& msg_frame) {
    const std::string& f = in.frame_override.empty() ? msg_frame : in.frame_override;
    if (in.sensor_T_base && in.cached_frame == f) return true;
    if (f.empty() || f == base_frame_) {
      in.sensor_T_base = Pose3();
    } else {
      try {
        in.sensor_T_base =
            toGtsam(tf_buffer_.lookupTransform(f, base_frame_, tf2::TimePointZero).transform);
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "'%s' ignored: no TF between %s and %s (%s)", in.name.c_str(), f.c_str(),
                             base_frame_.c_str(), e.what());
        return false;
      }
    }
    in.cached_frame = f;
    return true;
  }

  void onOdometry(Input& in, const nav_msgs::msg::Odometry& m) {
    // RTAB-Map reports lost tracking as a null pose, or as a variance of 9999.
    if (!validQuaternion(m.pose.pose.orientation) || m.pose.covariance[0] >= 9999.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "'%s' reports it is lost", in.name.c_str());
      graph_->breakSource(in.id);
      return;
    }
    if (!mounting(in, m.child_frame_id)) return;
    graph_->addOdometry(in.id, stamp(in, m.header.stamp), toGtsam(m.pose.pose) * *in.sensor_T_base);
  }

  void onImu(Input& in, const sensor_msgs::msg::Imu& m) {
    if (!mounting(in, m.header.frame_id)) return;
    const Rot3 R_ib = in.sensor_T_base->rotation();
    const double t = stamp(in, m.header.stamp);
    if (!in.gyro) {
      if (m.orientation_covariance[0] < 0 || !validQuaternion(m.orientation)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "'%s' has no orientation, set %s.use: gyro", in.name.c_str(), in.name.c_str());
        return;
      }
      graph_->addOrientation(in.id, t, toGtsam(m.orientation) * R_ib);
      return;
    }
    const Vector3 w = R_ib.unrotate(
        gtsam::Point3(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z));
    if (!in.bias_ready) {
      if (w.norm() > 0.1) {  // moving: start over
        in.bias_start = -1;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "'%s' needs the rover still for %.0f s to measure the gyro bias",
                             in.name.c_str(), in.bias_time);
        return;
      }
      if (in.bias_start < 0) { in.bias_start = t; in.bias_sum.setZero(); in.bias_n = 0; }
      in.bias_sum += w;
      ++in.bias_n;
      if (t - in.bias_start < in.bias_time) return;
      in.bias = in.bias_sum / in.bias_n;
      in.bias_ready = true;
      RCLCPP_INFO(get_logger(), "'%s' gyro bias [%.4f %.4f %.4f] rad/s", in.name.c_str(),
                  in.bias.x(), in.bias.y(), in.bias.z());
    }
    const Vector3 wc = w - in.bias;
    if (in.last_t >= 0 && t <= in.last_t) return;
    if (in.last_t >= 0) in.R = in.R * Rot3::Expmap(0.5 * (wc + in.last_w) * (t - in.last_t));
    in.last_t = t;
    in.last_w = wc;
    graph_->addOrientation(in.id, t, in.R);
  }

  void onAbsolute(Input& in, const geometry_msgs::msg::PoseWithCovarianceStamped& m, bool position_only) {
    if (m.header.frame_id != map_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "'%s' ignored: frame is '%s', expected '%s'",
                           in.name.c_str(), m.header.frame_id.c_str(), map_frame_.c_str());
      return;
    }
    const auto& pm = m.pose.pose;
    std::optional<gtsam::Matrix6> cov;
    const gtsam::Matrix6 c =
        Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(m.pose.covariance.data());
    if (in.use_msg_cov && c(0, 0) > 0 && c.allFinite()) cov = swapBlocks(c);
    const double t = stamp(in, m.header.stamp);

    if (position_only) {
      const Pose3 p(Rot3(), gtsam::Point3(pm.position.x, pm.position.y, pm.position.z));
      if (p.translation().allFinite()) graph_->addAbsolute(in.id, t, p, cov);
      return;
    }
    if (!validQuaternion(pm.orientation)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "'%s' ignored: invalid orientation",
                           in.name.c_str());
      return;
    }
    // The message has no child frame, so it is the base unless sensor_frame says otherwise.
    if (!mounting(in, "")) return;
    const Pose3 sensor = toGtsam(pm);
    if (cov) {
      const gtsam::Matrix6 Rt = blockRotation(sensor.rotation().inverse());
      const gtsam::Matrix6 A = in.sensor_T_base->inverse().AdjointMap() * Rt;
      cov = A * *cov * A.transpose();
    }
    graph_->addAbsolute(in.id, t, sensor * *in.sensor_T_base, cov);
  }

  // -------------------------------------------------------------- output

  void step() {
    const auto t0 = std::chrono::steady_clock::now();
    const size_t before = graph_->size();
    if (graph_->step()) {
      dirty_ = true;
      last_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      max_ms_ = std::max(max_ms_, last_ms_);
    }
    if (graph_->size() > before) publishOdometry();
    if (publish_tf_ && graph_->size() > 0) publishTf();
  }

  void publishOdometry() {
    const size_t i = graph_->size() - 1;
    nav_msgs::msg::Odometry m;
    m.header.frame_id = map_frame_;
    m.header.stamp = rclcpp::Time(static_cast<int64_t>(graph_->nodeTime(i) * 1e9));
    m.child_frame_id = base_frame_;
    m.pose.pose = toMsg(graph_->pose(i));
    const gtsam::Matrix6 B = blockRotation(graph_->pose(i).rotation());
    Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(m.pose.covariance.data()) =
        swapBlocks(B * graph_->marginal(i) * B.transpose());
    pub_odom_->publish(m);
  }

  void publishTf() {
    const size_t i = graph_->size() - 1;
    if (static_cast<long>(i) != tf_node_) {
      try {
        const rclcpp::Time t(static_cast<int64_t>(graph_->nodeTime(i) * 1e9), get_clock()->get_clock_type());
        odom_T_base_ = toGtsam(tf_buffer_.lookupTransform(odom_frame_, base_frame_, t).transform);
        tf_node_ = static_cast<long>(i);
      } catch (const tf2::TransformException& e) {
        // Usually just a few ms early; the previous node is used until it arrives.
        if (graph_->size() > 1 && (tf_node_ < 0 || static_cast<long>(i) - tf_node_ > 10))
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "no %s -> %s transform, so %s -> %s is stale: %s", odom_frame_.c_str(),
                               base_frame_.c_str(), map_frame_.c_str(), odom_frame_.c_str(), e.what());
      }
    }
    if (tf_node_ < 0) return;
    const Pose3 T = graph_->pose(tf_node_) * odom_T_base_.inverse();
    geometry_msgs::msg::TransformStamped m;
    m.header.stamp = get_clock()->now() + rclcpp::Duration::from_seconds(tf_tolerance_);
    m.header.frame_id = map_frame_;
    m.child_frame_id = odom_frame_;
    const auto p = toMsg(T);
    m.transform.translation.x = p.position.x;
    m.transform.translation.y = p.position.y;
    m.transform.translation.z = p.position.z;
    m.transform.rotation = p.orientation;
    tf_broadcaster_.sendTransform(m);
  }

  static std_msgs::msg::ColorRGBA color(int source) {
    static const float c[][3] = {{0.27f, 0.53f, 0.93f}, {0.96f, 0.62f, 0.15f}, {0.30f, 0.75f, 0.45f},
                                 {0.80f, 0.36f, 0.80f}, {0.25f, 0.80f, 0.85f}, {0.93f, 0.85f, 0.25f}};
    std_msgs::msg::ColorRGBA o;
    o.a = 1.0f;
    if (source < 0) { o.r = 1.0f; return o; }  // gap bridge: red
    const auto& v = c[source % 6];
    o.r = v[0]; o.g = v[1]; o.b = v[2];
    return o;
  }

  void publishGraph() {
    if (!dirty_) return;
    dirty_ = false;
    std_msgs::msg::Header h;
    h.frame_id = map_frame_;
    h.stamp = get_clock()->now();

    nav_msgs::msg::Path path;
    geometry_msgs::msg::PoseArray poses;
    path.header = poses.header = h;
    path.poses.reserve(graph_->size());
    poses.poses.reserve(graph_->size());
    for (size_t i = 0; i < graph_->size(); ++i) {
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = map_frame_;
      p.header.stamp = rclcpp::Time(static_cast<int64_t>(graph_->nodeTime(i) * 1e9));
      p.pose = toMsg(graph_->pose(i));
      poses.poses.push_back(p.pose);
      path.poses.push_back(p);
    }

    visualization_msgs::msg::MarkerArray arr;
    // Zero stamp: RViz draws it with the latest TF, whatever the remote clock says.
    const auto marker = [&](const std::string& ns, int type, double scale, int source) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = map_frame_;
      m.ns = ns;
      m.type = type;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = m.scale.z = scale;
      m.color = color(source);
      return m;
    };
    using M = visualization_msgs::msg::Marker;
    auto spheres = marker("nodes", M::SPHERE_LIST, 0.06, 0);
    spheres.color.r = spheres.color.g = spheres.color.b = 0.95f;
    for (size_t i = 0; i < graph_->size(); ++i)
      spheres.points.push_back(toMsg(graph_->pose(i).translation()));
    arr.markers.push_back(spheres);

    std::map<int, M> lines;
    for (const auto& e : graph_->edges()) {
      auto it = lines.find(e.source);
      if (it == lines.end()) {
        const std::string n = e.source < 0 ? "gap" : graph_->sourceConfig(e.source).name;
        it = lines.emplace(e.source, marker("edges/" + n, M::LINE_LIST, 0.02, e.source)).first;
      }
      // Lift each source slightly so parallel edges stay visible.
      const gtsam::Point3 up(0, 0, 0.03 * (e.source + 1));
      it->second.points.push_back(toMsg(gtsam::Point3(graph_->pose(e.i).translation() + up)));
      it->second.points.push_back(toMsg(gtsam::Point3(graph_->pose(e.j).translation() + up)));
    }
    for (auto& l : lines) arr.markers.push_back(l.second);

    std::map<int, M> abs;
    for (const auto& e : graph_->absoluteEdges()) {
      auto it = abs.find(e.source);
      if (it == abs.end())
        it = abs.emplace(e.source, marker("absolute/" + graph_->sourceConfig(e.source).name, M::LINE_LIST,
                                          0.015, e.source)).first;
      it->second.points.push_back(toMsg(graph_->pose(e.node).translation()));
      it->second.points.push_back(toMsg(e.measured));
    }
    for (auto& l : abs) arr.markers.push_back(l.second);

    pub_path_->publish(path);
    pub_nodes_->publish(poses);
    pub_markers_->publish(arr);
  }

  void status() {
    std::string s;
    for (const auto& in : inputs_) {
      const auto& st = graph_->stats(in->id);
      if (st.received == 0) {
        RCLCPP_WARN(get_logger(), "no usable data from '%s' on %s", in->name.c_str(), in->topic.c_str());
        continue;
      }
      s += " | " + in->name + ": " + std::to_string(st.factors) + " factors";
      if (st.missed) s += ", " + std::to_string(st.missed) + " missed";
      if (st.resets) s += ", " + std::to_string(st.resets) + " resets";
    }
    RCLCPP_INFO(get_logger(), "%zu nodes, solve %.1f ms (max %.1f)%s", graph_->size(), last_ms_, max_ms_,
                s.c_str());
  }

  std::string map_frame_, odom_frame_, base_frame_, init_source_;
  bool publish_tf_ = true, dirty_ = false;
  double tf_tolerance_ = 0.1, last_ms_ = 0, max_ms_ = 0;
  long tf_node_ = -1;
  Pose3 odom_T_base_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  std::unique_ptr<PoseGraph> graph_;
  std::vector<std::shared_ptr<Input>> inputs_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_nodes_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::TimerBase::SharedPtr step_timer_, viz_timer_, status_timer_;
};

}  // namespace rover_pose_graph

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<rover_pose_graph::PoseGraphNode>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("pose_graph"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
