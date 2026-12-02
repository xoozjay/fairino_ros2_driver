// Forward-kinematics cross-check against controller flange_cur_pos using KDL.
#pragma once

#include <array>
#include <memory>
#include <string>

namespace fr_robot_driver
{
struct FkCheckResult
{
  bool ok = false;
  double pos_error_mm = 0.0;
  double angle_error_deg = 0.0;
  std::string detail;
};

class FkChecker
{
public:
  FkChecker();
  ~FkChecker();
  FkChecker(const FkChecker &) = delete;
  FkChecker & operator=(const FkChecker &) = delete;

  // Builds the 6-DOF KDL chain from <tf_prefix>base_link to <tf_prefix>flange.
  // Returns false and populates error_out if the URDF or chain is invalid.
  bool initFromUrdf(
    const std::string & urdf_xml, const std::string & tf_prefix, std::string & error_out);

  // q_deg in degrees; flange_pose is [x, y, z (mm), rx, ry, rz (deg)], R = Rz * Ry * Rx.
  FkCheckResult check(
    const std::array<double, 6> & q_deg, const std::array<double, 6> & flange_pose,
    double pos_tol_mm, double angle_tol_deg) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace fr_robot_driver
