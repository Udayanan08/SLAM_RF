// Custom GTSAM factors. They compile against GTSAM 4.2 (boost::optional) and 4.3+ (Matrix*).
#pragma once
#include <gtsam/config.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#if __has_include(<gtsam/nonlinear/NoiseModelFactorN.h>)
#include <gtsam/nonlinear/NoiseModelFactorN.h>  // moved to its own header in 4.3
#endif

namespace rover_pose_graph {

#if GTSAM_VERSION_NUMERIC >= 40300
using OptMatrix = gtsam::OptionalMatrixType;
#define RPG_OPT_NONE
#else
using OptMatrix = boost::optional<gtsam::Matrix&>;
#define RPG_OPT_NONE = boost::none
#endif

/// Flat-ground constraint: z = 0 and body z-axis vertical. Error: [z, tilt_x, tilt_y].
class PlanarFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3> {
 public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose3>;
  using Base::evaluateError;
  PlanarFactor(gtsam::Key k, const gtsam::SharedNoiseModel& m) : Base(m, k) {}

  gtsam::Vector evaluateError(const gtsam::Pose3& T, OptMatrix H RPG_OPT_NONE) const override {
    gtsam::Matrix36 Dt, DR;
    const gtsam::Point3 t = T.translation(Dt);
    const gtsam::Rot3 R = T.rotation(DR);
    gtsam::Matrix33 Du;
    const gtsam::Point3 up = R.unrotate(gtsam::Point3(0, 0, 1), Du);
    if (H) {
      gtsam::Matrix J(3, 6);
      J.row(0) = Dt.row(2);
      J.bottomRows(2) = (Du * DR).topRows(2);
      *H = J;
    }
    return gtsam::Vector3(t.z(), up.x(), up.y());
  }
};

/// Absolute roll/pitch from an IMU orientation: where the map's "up" points in the body frame.
class TiltFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3> {
 public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose3>;
  using Base::evaluateError;
  TiltFactor(gtsam::Key k, const gtsam::Point3& up_body, const gtsam::SharedNoiseModel& m)
      : Base(m, k), up_(up_body) {}

  gtsam::Vector evaluateError(const gtsam::Pose3& T, OptMatrix H RPG_OPT_NONE) const override {
    gtsam::Matrix36 DR;
    gtsam::Matrix33 Du;
    const gtsam::Rot3 R = T.rotation(DR);
    const gtsam::Point3 up = R.unrotate(gtsam::Point3(0, 0, 1), Du);
    if (H) *H = Du * DR;
    return up - up_;
  }

 private:
  gtsam::Point3 up_;
};

/// Relative rotation between two poses (IMU). Leaves translation unconstrained.
class RelativeRotationFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3> {
 public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3>;
  using Base::evaluateError;
  RelativeRotationFactor(gtsam::Key i, gtsam::Key j, const gtsam::Rot3& dR,
                         const gtsam::SharedNoiseModel& m)
      : Base(m, i, j), dR_(dR) {}

  gtsam::Vector evaluateError(const gtsam::Pose3& Ti, const gtsam::Pose3& Tj,
                              OptMatrix Hi RPG_OPT_NONE, OptMatrix Hj RPG_OPT_NONE) const override {
    gtsam::Matrix36 DRi, DRj;
    const gtsam::Rot3 Ri = Ti.rotation(DRi), Rj = Tj.rotation(DRj);
    gtsam::Matrix33 Bi, Bj, L;
    const gtsam::Rot3 between = Ri.between(Rj, Bi, Bj);
    // d/d(between) of dR^-1 * between is identity in the right tangent space.
    const gtsam::Vector3 e = gtsam::Rot3::Logmap(dR_.inverse() * between, L);
    if (Hi) *Hi = L * Bi * DRi;
    if (Hj) *Hj = L * Bj * DRj;
    return e;
  }

 private:
  gtsam::Rot3 dR_;
};

/// Position of a point fixed to the robot (e.g. an antenna), measured in the map frame.
class LeverArmPositionFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3> {
 public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose3>;
  using Base::evaluateError;
  LeverArmPositionFactor(gtsam::Key k, const gtsam::Point3& measured, const gtsam::Point3& lever,
                         const gtsam::SharedNoiseModel& m)
      : Base(m, k), z_(measured), lever_(lever) {}

  gtsam::Vector evaluateError(const gtsam::Pose3& T, OptMatrix H RPG_OPT_NONE) const override {
    gtsam::Matrix36 D;
    const gtsam::Point3 p = T.transformFrom(lever_, D);
    if (H) *H = D;
    return p - z_;
  }

 private:
  gtsam::Point3 z_, lever_;
};

}  // namespace rover_pose_graph
