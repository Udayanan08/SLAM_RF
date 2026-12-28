#include <gtest/gtest.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <cmath>

#include "rover_pose_graph/factors.hpp"
#include "rover_pose_graph/pose_graph.hpp"

using namespace rover_pose_graph;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;

static Pose3 circle(double t, double r = 3, double w = 0.2) {
  return Pose3(Rot3::Yaw(w * t), Point3(r * std::sin(w * t), r * (1 - std::cos(w * t)), 0));
}
static SourceConfig src(const std::string& n, SourceType t) {
  SourceConfig c; c.name = n; c.type = t; return c;
}

template <class F>
static void checkJacobians(const F& f, const gtsam::Values& v) {
  const auto num = gtsam::linearizeNumerically(f, v, 1e-6);
  const auto ana = f.linearize(v);
  EXPECT_TRUE(gtsam::assert_equal(num.jacobian().first, ana->jacobian().first, 1e-5));
}

TEST(Factors, Jacobians) {
  const Pose3 A(Rot3::RzRyRx(0.3, -0.4, 1.0), Point3(1, 2, 3)), B(Rot3::RzRyRx(-0.2, 0.5, 2.0), Point3(-1, 4, 2));
  gtsam::Values v;
  v.insert(0, A);
  v.insert(1, B);
  const auto m = gtsam::noiseModel::Unit::Create(3);
  checkJacobians(PlanarFactor(0, m), v);
  checkJacobians(TiltFactor(0, Point3(0.1, 0.2, 0.97), m), v);
  checkJacobians(RelativeRotationFactor(0, 1, Rot3::RzRyRx(0.1, 0.2, 0.3), m), v);
  checkJacobians(LeverArmPositionFactor(0, Point3(1, 1, 1), Point3(0.3, -0.2, 0.5), m), v);
}

TEST(Graph, FollowsOdometryWhenItIsPerfect) {
  for (bool planar : {true, false}) {
    GraphConfig c; c.planar = planar;
    PoseGraph g(c);
    const int o = g.addSource(src("odom", SourceType::Odometry));
    for (double t = 0; t < 20; t += 0.05) { g.addOdometry(o, t, circle(t)); g.step(); }
    ASSERT_GT(g.size(), 30u);
    for (size_t i = 0; i < g.size(); ++i)
      EXPECT_TRUE(g.pose(i).equals(circle(g.nodeTime(i)), 1e-3));
  }
}

TEST(Graph, NoNewNodesWhileParked) {
  PoseGraph g(GraphConfig{});
  const int o = g.addSource(src("odom", SourceType::Odometry));
  for (double t = 0; t < 100; t += 0.05) { g.addOdometry(o, t, Pose3()); g.step(); }
  EXPECT_EQ(g.size(), 1u);
  // Longer than the buffer: the node must still connect afterwards.
  for (double t = 0; t < 5; t += 0.05) { g.addOdometry(o, 100 + t, circle(t)); g.step(); }
  EXPECT_TRUE(g.pose(g.size() - 1).equals(circle(g.nodeTime(g.size() - 1) - 100), 1e-3));
}

TEST(Graph, LateSourceStillAddsAllFactors) {
  PoseGraph g(GraphConfig{});
  const int o = g.addSource(src("odom", SourceType::Odometry));
  const int v = g.addSource(src("vo", SourceType::Odometry));
  for (int k = 0; k < 400; ++k) {
    const double t = 0.05 * k;
    g.addOdometry(o, t, circle(t));
    if (t >= 0.4) g.addOdometry(v, t - 0.4, Pose3(Rot3::Yaw(1), Point3(5, 5, 0)) * circle(t - 0.4));
    g.step();
  }
  EXPECT_EQ(g.stats(o).factors, g.size() - 1);
  EXPECT_EQ(g.stats(v).missed, 0u);
  EXPECT_GE(g.stats(v).factors + 3, g.size());
}

TEST(Graph, OdometryResetIsBridgedByTheOtherSource) {
  PoseGraph g(GraphConfig{});
  const int o = g.addSource(src("odom", SourceType::Odometry));
  const int v = g.addSource(src("vo", SourceType::Odometry));
  for (int k = 0; k < 600; ++k) {
    const double t = 0.05 * k;
    // The first odometry restarts from zero at t = 15.
    g.addOdometry(o, t, t < 15 ? circle(t) : circle(15).between(circle(t)));
    g.addOdometry(v, t, circle(t));
    g.step();
  }
  EXPECT_EQ(g.stats(o).resets, 1u);
  for (const auto& e : g.edges()) EXPECT_GE(e.source, 0);
  EXPECT_TRUE(g.pose(g.size() - 1).equals(circle(g.nodeTime(g.size() - 1)), 1e-2));
}

TEST(Graph, SingleOdometryLossLeavesALooseGap) {
  PoseGraph g(GraphConfig{});
  const int o = g.addSource(src("odom", SourceType::Odometry));
  for (int k = 0; k < 600; ++k) {
    const double t = 0.05 * k;
    if (k == 300) g.breakSource(o);
    if (k >= 300 && k < 320) continue;
    g.addOdometry(o, t, k < 300 ? circle(t) : Pose3(Rot3(), Point3(50, 0, 0)) * circle(t));
    g.step();
  }
  int gaps = 0;
  for (const auto& e : g.edges()) gaps += e.source == -1;
  EXPECT_EQ(gaps, 1);
  EXPECT_GT(g.nodeTime(g.size() - 1), 29.0);
}

TEST(Graph, PositionFixesRemoveDriftAndFindHeading) {
  GraphConfig c;
  c.init_source = "rf";
  c.prior_trans_sigma = 1.0;
  c.prior_rot_sigma = 3.0;
  PoseGraph g(c);
  const int o = g.addSource(src("odom", SourceType::Odometry));
  auto rf = src("rf", SourceType::Absolute);
  rf.position_only = true;
  rf.lever = Point3(0.3, 0.1, 0.4);
  rf.abs_trans_sigma = 0.05;
  const int a = g.addSource(rf);
  // The map is rotated with respect to the start and the odometry over-reports turns by 10 %.
  const Pose3 W(Rot3::Yaw(1.0), Point3(10, -5, 0));
  Pose3 od;
  for (int k = 0; k < 1200; ++k) {
    const double t = 0.05 * k;
    if (k) {
      const Pose3 d = circle(t - 0.05).between(circle(t));
      od = od * Pose3(Rot3::Yaw(1.1 * d.rotation().yaw()), d.translation());
    }
    g.addOdometry(o, t, od);
    if (k % 20 == 7)  // not aligned with the nodes
      g.addAbsolute(a, t, Pose3(Rot3(), (W * circle(t)).transformFrom(rf.lever)));
    g.step();
  }
  for (size_t i = 0; i < g.size(); ++i) {
    const Pose3 truth = W * circle(g.nodeTime(i));
    EXPECT_LT((g.pose(i).translation() - truth.translation()).norm(), 0.15);
    EXPECT_LT(gtsam::Rot3::Logmap(g.pose(i).rotation().between(truth.rotation())).norm(), 0.1);
  }
}

TEST(Graph, PoseFixBetweenNodesIsCarriedToTheNode) {
  PoseGraph g(GraphConfig{});
  const int o = g.addSource(src("odom", SourceType::Odometry));
  const int a = g.addSource(src("tag", SourceType::Absolute));
  gtsam::Matrix6 cov = gtsam::Matrix6::Zero();  // e.g. a 2D localiser: z, roll, pitch are zero
  cov(2, 2) = cov(3, 3) = cov(4, 4) = 1e-4;
  for (int k = 0; k < 400; ++k) {
    const double t = 0.05 * k;
    g.addOdometry(o, t, circle(t));
    if (k % 10 == 3) g.addAbsolute(a, t, circle(t), cov);
    g.step();
  }
  EXPECT_GT(g.stats(a).factors, 20u);
  for (size_t i = 0; i < g.size(); ++i) EXPECT_TRUE(g.pose(i).equals(circle(g.nodeTime(i)), 2e-3));
}

TEST(Graph, ImuTiltRecoversARampIn3DOnly) {
  for (bool planar : {true, false}) {
    GraphConfig c; c.planar = planar;
    PoseGraph g(c);
    auto wheel = src("wheel", SourceType::Odometry);
    wheel.planar = true;
    const int o = g.addSource(wheel), im = g.addSource(src("imu", SourceType::Imu));
    // 5 m flat, then a 0.2 rad ramp for 5 m. Wheels only see distance.
    for (int k = 0; k < 401; ++k) {
      const double t = 0.05 * k, s = 0.5 * t;
      g.addOdometry(o, t, Pose3(Rot3(), Point3(s, 0, 0)));
      g.addOrientation(im, t, Rot3::Pitch(s > 5 ? -0.2 : 0.0));
      g.step();
    }
    const Pose3 end = g.pose(g.size() - 1);
    const double up = (0.5 * g.nodeTime(g.size() - 1) - 5) * std::sin(0.2);
    EXPECT_NEAR(end.z(), planar ? 0.0 : up, planar ? 1e-3 : 0.1);
    EXPECT_NEAR(end.rotation().pitch(), planar ? 0.0 : -0.2, 0.02);
  }
}
