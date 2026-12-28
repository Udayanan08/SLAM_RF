// Pose graph core. No ROS in here, so it can be unit tested and reused.
//
// Every relative source (odometry, IMU) is time-stamped into its own buffer. When the driving
// odometry has moved far enough, a node is created at its stamp; each source then adds its own
// factor between consecutive nodes once its (possibly delayed) data covers the node time.
#pragma once
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rover_pose_graph {

enum class SourceType { Odometry, Imu, Absolute };

struct SourceConfig {
  std::string name;
  SourceType type = SourceType::Odometry;
  double robust_k = 0.0;  // Huber threshold in sigmas, 0 = off

  // Odometry: sigma = floor + k * motion
  double trans_floor = 0.01, trans_per_m = 0.05, trans_per_rad = 0.02;
  double rot_floor = 0.01, rot_per_m = 0.01, rot_per_rad = 0.05;
  bool planar = false;           // source cannot see z/roll/pitch changes (wheels)
  double planar_rot_sigma = 0.2; // roll/pitch sigma used for planar sources in 3D [rad]
  double max_speed = 3.0;        // faster apparent motion is treated as an odometry reset
  double max_yaw_rate = 4.0;

  // IMU: sigma = floor + drift * dt
  double imu_rot_floor = 0.005, imu_rot_drift = 0.001;
  bool imu_use_tilt = true;      // 3D only: absolute roll/pitch from the orientation
  double imu_tilt_sigma = 0.03;

  // Absolute
  bool position_only = false;
  double abs_trans_sigma = 0.1, abs_rot_sigma = 0.1;  // used when the message has no covariance
  double abs_trans_floor = 0.02, abs_rot_floor = 0.01;
  gtsam::Point3 lever{0, 0, 0};  // sensor position in the base frame (position_only)
};

struct GraphConfig {
  bool planar = true;            // true = 2D mode, false = full 3D
  double node_distance = 0.25, node_angle = 0.2;
  double max_sample_gap = 0.5;   // longest gap to interpolate over [s]
  double source_wait = 1.0;      // how long to wait for late sources [s]
  double driver_timeout = 0.5;   // switch to the next odometry when this far behind [s]
  double buffer_time = 30.0;
  double planar_sigma = 1e-3;
  double prior_trans_sigma = 0.01, prior_rot_sigma = 0.01;
  double gap_trans_sigma = 1.0, gap_rot_sigma = 1.0;  // bridge used when all odometry is lost
  double relinearize_threshold = 0.05;
  std::string init_source;       // absolute source defining the first pose; empty = origin
  gtsam::Pose3 initial_pose;
};

struct Edge {
  size_t i, j;
  int source;  // index of the source, -1 = gap bridge
};
struct AbsoluteEdge {
  size_t node;
  gtsam::Point3 measured;
  int source;
};

struct SourceStats {
  size_t received = 0, factors = 0, resets = 0, missed = 0;
  double last_time = 0;
};

class PoseGraph {
 public:
  using Logger = std::function<void(const std::string&)>;
  explicit PoseGraph(const GraphConfig& cfg, Logger log = {});

  int addSource(const SourceConfig& cfg);

  /// Pose of the base in the source's own odometry frame.
  void addOdometry(int src, double t, const gtsam::Pose3& pose);
  /// Orientation of the base in the IMU's own world frame (z up).
  void addOrientation(int src, double t, const gtsam::Rot3& R);
  /// Base pose in the map (or sensor position if position_only). `cov` uses the GTSAM order
  /// (rotation, translation) in the body frame for poses, and the map frame 3x3 (in the lower
  /// right block) for positions.
  void addAbsolute(int src, double t, const gtsam::Pose3& pose,
                   const std::optional<gtsam::Matrix6>& cov = std::nullopt);
  /// Declare the source lost: nothing is connected across this point.
  void breakSource(int src);

  /// Create nodes/factors from the buffered data and optimise. True if the graph changed.
  bool step();

  size_t size() const { return nodes_.size(); }
  double nodeTime(size_t i) const { return nodes_[i].t; }
  const gtsam::Pose3& pose(size_t i) const { return nodes_[i].est; }
  gtsam::Matrix6 marginal(size_t i) const;  // GTSAM order, body frame
  const std::vector<Edge>& edges() const { return edges_; }
  const std::vector<AbsoluteEdge>& absoluteEdges() const { return abs_edges_; }
  const SourceConfig& sourceConfig(int i) const { return sources_[i].cfg; }
  const SourceStats& stats(int i) const { return sources_[i].stats; }
  int numSources() const { return static_cast<int>(sources_.size()); }
  int driver() const { return driver_; }

 private:
  struct Sample { double t; gtsam::Pose3 pose; };
  struct AbsSample { double t; gtsam::Pose3 pose; std::optional<gtsam::Matrix6> cov; };
  struct Record { int epoch = -1; gtsam::Pose3 pose; };
  struct Node { double t; gtsam::Pose3 est; std::vector<Record> rec; };
  struct Source {
    SourceConfig cfg;
    std::deque<Sample> buffer;
    std::deque<AbsSample> pending;
    int epoch = 0;
    size_t next = 0;           // next node this source has to be linked to
    long last_abs_node = -1;
    SourceStats stats;
  };

  static gtsam::Key key(size_t i) { return gtsam::Symbol('x', i); }
  bool pushSample(Source& s, double t, const gtsam::Pose3& pose);
  std::optional<gtsam::Pose3> interpolate(const Source& s, double t) const;
  double newestOdometry() const;
  bool initialise();
  bool createNode();
  void pushNode(double t, const gtsam::Pose3& est);
  void linkRelative(int idx);
  void linkAbsolute(int idx);
  void addAbsoluteFactor(int idx, size_t node, const AbsSample& m, const gtsam::Pose3& delta);
  gtsam::Pose3 flatten(const gtsam::Pose3& p) const;
  gtsam::SharedNoiseModel robust(const gtsam::SharedNoiseModel& m, double k) const;
  void optimise();
  void resetIsam();
  void log(const std::string& s) const { if (log_) log_(s); }

  GraphConfig cfg_;
  Logger log_;
  std::vector<Source> sources_;
  std::vector<Node> nodes_;
  std::vector<Edge> edges_;
  std::vector<AbsoluteEdge> abs_edges_;
  std::unique_ptr<gtsam::ISAM2> isam_;
  gtsam::NonlinearFactorGraph all_factors_, new_factors_;
  gtsam::Values new_values_;
  int driver_ = -1;
  double first_data_ = -1;
};

}  // namespace rover_pose_graph
