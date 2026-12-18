#pragma once
#include "fr3_cooperative_control/common.hpp"
namespace prism_test {
inline bool isSupportedBox(const std::string & shape, const std::vector<double> & dimensions) {
  return (shape=="cuboid" && dimensions==std::vector<double>{.06,.04,.035}) ||
    (shape=="cube" && dimensions==std::vector<double>{.04,.04,.04});
}
inline Eigen::Vector3d halfExtents(const Eigen::Matrix3d & rotation,
  const Eigen::Vector3d & dimensions, bool cylinder) {
  if(cylinder) {
    const Eigen::Vector3d radial=rotation.col(0).cwiseProduct(rotation.col(0))+
      rotation.col(1).cwiseProduct(rotation.col(1));
    return (radial.cwiseSqrt()*dimensions.x()+rotation.col(2).cwiseAbs()*dimensions.z())/2;
  }
  return rotation.cwiseAbs()*dimensions/2;
}
inline double sideGraspWidth(const fr3_cooperative_control::Pose & box,const Eigen::Vector3d & axis,
  const Eigen::Vector3d & dimensions=Eigen::Vector3d(.06,.04,.035), bool cylinder=false) {
  using fr3_cooperative_control::require;
  require(axis.allFinite() && std::abs(axis.norm()-1)<1e-6,"Invalid prism closing axis");
  const Eigen::Vector3d local=fr3_cooperative_control::rotation(box).inverse()*axis;
  if(cylinder) {
    require(std::abs(local.z())<.00873,"Cylinder is tilted relative to the side grasp");
    return dimensions.x();
  }
  const double width=local.cwiseAbs().dot(dimensions);
  for(double nominal:{.04,.06}) if(std::abs(width-nominal)<.001) return nominal;
  throw std::runtime_error("Prism is not aligned for a qualified 40/60 mm side grasp");
}
}
