#pragma once

#include <tumble/body.hpp>

namespace tumble {

inline bool is_finite_pose(const Transform &pose)
{
  const Quat &q = pose.rotation;
  return is_finite(pose.position) && std::isfinite(q.x + q.y + q.z + q.w);
}

inline bool is_usable(const Material &material)
{
  const bool is_positive = material.friction >= 0 && material.restitution >= 0 && material.density >= 0;
  return is_positive && std::isfinite(material.friction + material.restitution + material.density);
}

} // namespace tumble
