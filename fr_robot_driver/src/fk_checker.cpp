#include "fr_robot_driver/fk_checker.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace fr_robot_driver
{
namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
}  // namespace

struct FkChecker::Impl
{
  bool initialized = false;
  KDL::Chain chain;
};

FkChecker::FkChecker()
: impl_(std::make_unique<Impl>())
{
}

FkChecker::~FkChecker() = default;

bool FkChecker::initFromUrdf(
  const std::string & urdf_xml, const std::string & tf_prefix, std::string & error_out)
{
  impl_->initialized = false;
  KDL::Tree tree;
  if (!kdl_parser::treeFromString(urdf_xml, tree)) {
    error_out = "failed to parse URDF into KDL tree";
    return false;
  }

  const std::string root = tf_prefix + "base_link";
  const std::string tip = tf_prefix + "flange";
  if (!tree.getChain(root, tip, impl_->chain)) {
    error_out = "failed to extract KDL chain from '" + root + "' to '" + tip + "'";
    return false;
  }

  if (impl_->chain.getNrOfJoints() != 6) {
    error_out = "expected 6 joints in chain '" + root + "' -> '" + tip +
      "', got " + std::to_string(impl_->chain.getNrOfJoints());
    return false;
  }

  impl_->initialized = true;
  return true;
}

FkCheckResult FkChecker::check(
  const std::array<double, 6> & q_deg, const std::array<double, 6> & flange_pose,
  double pos_tol_mm, double angle_tol_deg) const
{
  FkCheckResult res;
  if (!impl_->initialized) {
    res.detail = "FkChecker not initialized";
    return res;
  }

  KDL::JntArray q(6);
  for (unsigned int i = 0; i < 6; ++i) {
    q(i) = q_deg[i] * kDegToRad;
  }

  KDL::ChainFkSolverPos_recursive solver(impl_->chain);
  KDL::Frame fk_frame;
  if (solver.JntToCart(q, fk_frame) < 0) {
    res.detail = "KDL JntToCart failed";
    return res;
  }

  const double dx_mm = fk_frame.p.x() * 1000.0 - flange_pose[0];
  const double dy_mm = fk_frame.p.y() * 1000.0 - flange_pose[1];
  const double dz_mm = fk_frame.p.z() * 1000.0 - flange_pose[2];
  res.pos_error_mm = std::sqrt(dx_mm * dx_mm + dy_mm * dy_mm + dz_mm * dz_mm);

  const KDL::Rotation r_frame =
    KDL::Rotation::RotZ(flange_pose[5] * kDegToRad) *
    KDL::Rotation::RotY(flange_pose[4] * kDegToRad) *
    KDL::Rotation::RotX(flange_pose[3] * kDegToRad);
  const KDL::Rotation r_diff = fk_frame.M.Inverse() * r_frame;
  KDL::Vector axis;
  res.angle_error_deg = std::abs(r_diff.GetRotAngle(axis)) * kRadToDeg;

  res.ok = (res.pos_error_mm <= pos_tol_mm) && (res.angle_error_deg <= angle_tol_deg);

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "pos_err=" << res.pos_error_mm << "mm (tol " << pos_tol_mm
      << "mm), ang_err=" << res.angle_error_deg << "deg (tol " << angle_tol_deg << "deg)";
  res.detail = oss.str();
  return res;
}

}  // namespace fr_robot_driver
