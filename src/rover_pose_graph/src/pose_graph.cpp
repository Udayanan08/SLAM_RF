#include "rover_pose_graph/pose_graph.hpp"

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <cmath>

#include "rover_pose_graph/factors.hpp"

namespace rover_pose_graph {
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::Vector3;
using gtsam::Vector6;
namespace nm = gtsam::noiseModel;

PoseGraph::PoseGraph(const GraphConfig& cfg, Logger log) : cfg_(cfg), log_(std::move(log)) {
  resetIsam();
}

void PoseGraph::resetIsam() {
  gtsam::ISAM2Params p;
  p.relinearizeThreshold = cfg_.relinearize_threshold;
  p.relinearizeSkip = 1;
  isam_ = std::make_unique<gtsam::ISAM2>(p);
}

int PoseGraph::addSource(const SourceConfig& cfg) {
  if (!nodes_.empty()) throw std::logic_error("add all sources before the graph starts");
  sources_.emplace_back();
  sources_.back().cfg = cfg;
  return numSources() - 1;
}

Pose3 PoseGraph::flatten(const Pose3& p) const {
  if (!cfg_.planar) return p;
  return Pose3(Rot3::Yaw(p.rotation().yaw()), gtsam::Point3(p.x(), p.y(), 0));
}

gtsam::SharedNoiseModel PoseGraph::robust(const gtsam::SharedNoiseModel& m, double k) const {
  if (k <= 0) return m;
  return nm::Robust::Create(nm::mEstimator::Huber::Create(k), m);
}

// ---------------------------------------------------------------- input

void PoseGraph::breakSource(int src) {
  auto& s = sources_[src];
  if (s.buffer.empty()) return;  // already broken
  s.buffer.clear();
  ++s.epoch;
  ++s.stats.resets;
}

bool PoseGraph::pushSample(Source& s, double t, const Pose3& pose) {
  if (!s.buffer.empty() && t <= s.buffer.back().t) return false;  // duplicate or out of order
  s.buffer.push_back({t, pose});
  while (s.buffer.size() > 2 && s.buffer.front().t < t - cfg_.buffer_time) s.buffer.pop_front();
  s.stats.last_time = t;
  ++s.stats.received;
  if (first_data_ < 0) first_data_ = t;
  return true;
}

void PoseGraph::addOdometry(int src, double t, const Pose3& raw) {
  auto& s = sources_[src];
  const Pose3 pose = flatten(raw);
  if (!s.buffer.empty() && t > s.buffer.back().t) {
    const double dt = t - s.buffer.back().t;
    const Pose3 d = s.buffer.back().pose.between(pose);
    // Slack keeps stamp jitter from looking like a jump.
    if (d.translation().norm() > s.cfg.max_speed * dt + 0.2 ||
        Rot3::Logmap(d.rotation()).norm() > s.cfg.max_yaw_rate * dt + 0.3) {
      log("source '" + s.cfg.name + "' jumped, treating it as an odometry reset");
      breakSource(src);
    }
  }
  pushSample(s, t, pose);
}

void PoseGraph::addOrientation(int src, double t, const Rot3& R) {
  auto& s = sources_[src];
  if (!s.buffer.empty() && t - s.buffer.back().t > cfg_.max_sample_gap) breakSource(src);
  pushSample(s, t, Pose3(R, gtsam::Point3(0, 0, 0)));
}

void PoseGraph::addAbsolute(int src, double t, const Pose3& pose,
                            const std::optional<gtsam::Matrix6>& cov) {
  auto& s = sources_[src];
  if (!s.pending.empty() && t <= s.pending.back().t) return;
  s.pending.push_back({t, pose, cov});
  if (s.pending.size() > 1000) s.pending.pop_front();
  s.stats.last_time = t;
  ++s.stats.received;
}

std::optional<Pose3> PoseGraph::interpolate(const Source& s, double t) const {
  const auto& b = s.buffer;
  if (b.empty() || t < b.front().t || t > b.back().t) return std::nullopt;
  auto hi = std::lower_bound(b.begin(), b.end(), t,
                             [](const Sample& a, double v) { return a.t < v; });
  if (hi->t == t) return hi->pose;
  const auto lo = std::prev(hi);
  if (hi->t - lo->t > cfg_.max_sample_gap) return std::nullopt;
  const double a = (t - lo->t) / (hi->t - lo->t);
  const Vector6 xi = Pose3::Logmap(lo->pose.between(hi->pose));
  return lo->pose * Pose3::Expmap(a * xi);
}

double PoseGraph::newestOdometry() const {
  double t = -1;
  for (const auto& s : sources_)
    if (s.cfg.type == SourceType::Odometry && !s.buffer.empty()) t = std::max(t, s.buffer.back().t);
  return t;
}

// ---------------------------------------------------------------- nodes

void PoseGraph::pushNode(double t, const Pose3& est) {
  const size_t i = nodes_.size();
  nodes_.push_back({t, est, std::vector<Record>(sources_.size())});
  new_values_.insert(key(i), est);
  if (cfg_.planar)
    new_factors_.emplace_shared<PlanarFactor>(key(i), nm::Isotropic::Sigma(3, cfg_.planar_sigma));
}

bool PoseGraph::initialise() {
  const double newest = newestOdometry();
  if (newest < 0) return false;

  Pose3 start = cfg_.initial_pose;
  if (!cfg_.init_source.empty()) {
    bool found = false;
    for (const auto& s : sources_)
      if (s.cfg.name == cfg_.init_source && !s.pending.empty()) {
        const Pose3& m = s.pending.back().pose;
        start = s.cfg.position_only
                    ? Pose3(start.rotation(), m.translation() - start.rotation() * s.cfg.lever)
                    : m;
        found = true;
      }
    if (!found) return false;
  }

  for (int i = 0; i < numSources(); ++i) {
    const auto& s = sources_[i];
    if (s.cfg.type != SourceType::Odometry) continue;
    if (s.buffer.empty()) {
      if (newest - first_data_ < cfg_.source_wait) return false;  // give the preferred one time
      continue;
    }
    driver_ = i;
    pushNode(s.buffer.back().t, flatten(start));
    Vector6 sig;
    sig << Vector3::Constant(cfg_.prior_rot_sigma), Vector3::Constant(cfg_.prior_trans_sigma);
    new_factors_.addPrior(key(0), nodes_[0].est, nm::Diagonal::Sigmas(sig));
    log("graph started, driven by '" + s.cfg.name + "'");
    return true;
  }
  return false;
}

bool PoseGraph::createNode() {
  const Node& last = nodes_.back();
  const size_t li = nodes_.size() - 1;
  const double newest = newestOdometry();
  double newest_any = -1;
  for (int i = 0; i < numSources(); ++i) {
    const auto& s = sources_[i];
    if (s.cfg.type != SourceType::Odometry || s.buffer.empty()) continue;
    newest_any = std::max(newest_any, s.buffer.back().t);
    if (newest - s.buffer.back().t > cfg_.driver_timeout) continue;
    if (last.rec[i].epoch != s.epoch || s.next != nodes_.size()) continue;
    const Sample& now = s.buffer.back();
    if (now.t <= last.t) continue;
    if (i != driver_) {
      log("odometry driver is now '" + s.cfg.name + "'");
      driver_ = i;
    }
    const Pose3 d = last.rec[i].pose.between(now.pose);
    if (d.translation().norm() < cfg_.node_distance &&
        Rot3::Logmap(d.rotation()).norm() < cfg_.node_angle)
      return false;
    pushNode(now.t, nodes_[li].est * d);
    return true;
  }
  // No odometry is connected to the last node: bridge the gap loosely so the graph stays in one
  // piece, and carry on from there.
  if (newest_any - last.t > cfg_.source_wait + cfg_.driver_timeout) {
    for (int i = 0; i < numSources(); ++i) {
      const auto& s = sources_[i];
      if (s.cfg.type != SourceType::Odometry || s.buffer.empty()) continue;
      if (newest - s.buffer.back().t > cfg_.driver_timeout) continue;
      const double t = s.buffer.back().t;
      log("all odometry was lost, adding a loose gap edge");
      pushNode(t, nodes_[li].est);
      Vector6 sig;
      sig << Vector3::Constant(cfg_.gap_rot_sigma), Vector3::Constant(cfg_.gap_trans_sigma);
      new_factors_.emplace_shared<gtsam::BetweenFactor<Pose3>>(key(li), key(li + 1), Pose3(),
                                                               nm::Diagonal::Sigmas(sig));
      edges_.push_back({li, li + 1, -1});
      driver_ = i;
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------- factors

void PoseGraph::linkRelative(int idx) {
  Source& s = sources_[idx];
  const SourceConfig& c = s.cfg;
  const double newest = newestOdometry();
  while (s.next < nodes_.size()) {
    const size_t j = s.next;
    Node& nj = nodes_[j];
    const auto p = interpolate(s, nj.t);
    if (!p) {
      const bool passed = !s.buffer.empty() && s.buffer.back().t > nj.t;
      if (!passed && newest - nj.t < cfg_.source_wait) return;  // still may arrive
      ++s.stats.missed;
      ++s.next;
      continue;
    }
    nj.rec[idx] = {s.epoch, *p};
    ++s.next;

    if (c.type == SourceType::Imu && !cfg_.planar && c.imu_use_tilt) {
      new_factors_.emplace_shared<TiltFactor>(key(j), p->rotation().unrotate(gtsam::Point3(0, 0, 1)),
                                              nm::Isotropic::Sigma(3, c.imu_tilt_sigma));
    }
    if (j == 0 || nodes_[j - 1].rec[idx].epoch != s.epoch) continue;
    const Pose3 d = nodes_[j - 1].rec[idx].pose.between(*p);
    const double angle = Rot3::Logmap(d.rotation()).norm();

    if (c.type == SourceType::Imu) {
      Rot3 dR = d.rotation();
      if (cfg_.planar)  // heading change about the vertical, independent of mounting tilt
        dR = Rot3::Yaw(p->rotation().yaw() - nodes_[j - 1].rec[idx].pose.rotation().yaw());
      const double sigma = c.imu_rot_floor + c.imu_rot_drift * (nj.t - nodes_[j - 1].t);
      new_factors_.emplace_shared<RelativeRotationFactor>(
          key(j - 1), key(j), dR, robust(nm::Isotropic::Sigma(3, sigma), c.robust_k));
    } else {
      const double dist = d.translation().norm();
      const double st = c.trans_floor + c.trans_per_m * dist + c.trans_per_rad * angle;
      const double sr = c.rot_floor + c.rot_per_m * dist + c.rot_per_rad * angle;
      Vector6 sig;
      sig << sr, sr, sr, st, st, st;
      if (c.planar && !cfg_.planar) {
        sig(0) = sig(1) = c.planar_rot_sigma;
        // Unseen pitch leaks into body z over the length of the step.
        sig(5) = st + 0.5 * c.planar_rot_sigma * dist;
      }
      new_factors_.emplace_shared<gtsam::BetweenFactor<Pose3>>(
          key(j - 1), key(j), d, robust(nm::Diagonal::Sigmas(sig), c.robust_k));
    }
    edges_.push_back({j - 1, j, idx});
    ++s.stats.factors;
  }
}

void PoseGraph::linkAbsolute(int idx) {
  Source& s = sources_[idx];
  const double newest = newestOdometry();
  while (!s.pending.empty()) {
    const AbsSample m = s.pending.front();
    if (m.t < nodes_.front().t) { s.pending.pop_front(); ++s.stats.missed; continue; }
    // Latest node at or before the measurement.
    auto it = std::upper_bound(nodes_.begin(), nodes_.end(), m.t,
                               [](double t, const Node& n) { return t < n.t; });
    const size_t k = std::distance(nodes_.begin(), it) - 1;
    if (static_cast<long>(k) <= s.last_abs_node) { s.pending.pop_front(); continue; }

    // Odometry carries the measurement from its own stamp back to the node.
    std::optional<Pose3> delta;
    for (int o = 0; o < numSources() && !delta; ++o) {
      const auto& od = sources_[o];
      if (od.cfg.type != SourceType::Odometry || nodes_[k].rec[o].epoch != od.epoch) continue;
      if (const auto p = interpolate(od, m.t)) delta = nodes_[k].rec[o].pose.between(*p);
    }
    if (!delta) {
      if (newest - m.t < cfg_.source_wait) return;  // odometry has not caught up yet
      s.pending.pop_front();
      ++s.stats.missed;
      continue;
    }
    addAbsoluteFactor(idx, k, m, *delta);
    s.last_abs_node = static_cast<long>(k);
    s.pending.pop_front();
  }
}

void PoseGraph::addAbsoluteFactor(int idx, size_t k, const AbsSample& m, const Pose3& delta) {
  Source& s = sources_[idx];
  const SourceConfig& c = s.cfg;
  const double ft = c.abs_trans_floor * c.abs_trans_floor, fr = c.abs_rot_floor * c.abs_rot_floor;

  gtsam::Matrix6 cov = gtsam::Matrix6::Zero();
  if (m.cov) {
    cov = *m.cov;
  } else {
    cov.diagonal() << Vector3::Constant(c.abs_rot_sigma * c.abs_rot_sigma),
        Vector3::Constant(c.abs_trans_sigma * c.abs_trans_sigma);
  }
  cov.diagonal() += (Vector6() << fr, fr, fr, ft, ft, ft).finished();

  if (c.position_only) {
    gtsam::Point3 z = m.pose.translation();
    const gtsam::Point3 lever = delta.transformFrom(c.lever);
    if (cfg_.planar) z.z() = lever.z();
    const gtsam::Matrix3 ct = cov.bottomRightCorner<3, 3>();
    new_factors_.emplace_shared<LeverArmPositionFactor>(
        key(k), z, lever, robust(nm::Gaussian::Covariance(ct), c.robust_k));
  } else {
    // T_node = T_meas * delta^-1, so the body-frame covariance moves with Ad(delta).
    const gtsam::Matrix6 A = delta.AdjointMap();
    cov = A * cov * A.transpose();
    cov = 0.5 * (cov + cov.transpose()).eval();
    new_factors_.addPrior(key(k), flatten(m.pose) * delta.inverse(),
                          robust(nm::Gaussian::Covariance(cov), c.robust_k));
  }
  abs_edges_.push_back({k, m.pose.translation(), idx});
  ++s.stats.factors;
}

// ---------------------------------------------------------------- optimisation

bool PoseGraph::step() {
  if (nodes_.empty()) {
    if (!initialise()) return false;
  } else {
    createNode();
  }
  for (int i = 0; i < numSources(); ++i)
    if (sources_[i].cfg.type != SourceType::Absolute) linkRelative(i);
  for (int i = 0; i < numSources(); ++i)
    if (sources_[i].cfg.type == SourceType::Absolute) linkAbsolute(i);
  if (new_factors_.empty()) return false;
  optimise();
  return true;
}

void PoseGraph::optimise() {
  all_factors_.push_back(new_factors_);
  gtsam::Values est;
  try {
    isam_->update(new_factors_, new_values_);
    isam_->update();
    est = isam_->calculateEstimate();
  } catch (const std::exception& e) {
    log(std::string("iSAM2 failed (") + e.what() + "), rebuilding with a batch solve");
    gtsam::Values init;
    for (size_t i = 0; i < nodes_.size(); ++i) init.insert(key(i), nodes_[i].est);
    est = gtsam::LevenbergMarquardtOptimizer(all_factors_, init).optimize();
    resetIsam();
    isam_->update(all_factors_, est);
  }
  new_factors_.resize(0);
  new_values_.clear();
  for (size_t i = 0; i < nodes_.size(); ++i) nodes_[i].est = est.at<Pose3>(key(i));
}

gtsam::Matrix6 PoseGraph::marginal(size_t i) const { return isam_->marginalCovariance(key(i)); }

}  // namespace rover_pose_graph
