#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <stdexcept>

// Wheel travel and spin coordinates differ between the recorded models.
inline int set_probe_pose(const mjModel* m, mjData* d, const std::array<double, 6>& angles) {
  constexpr std::array names{"360_ref_ref1_frame", "yaw_joint1", "yaw_joint2", "yaw_joint3",
                             "yaw_joint4", "yaw_joint5"};
  int yaw_address = -1;
  for (size_t i = 0; i < names.size(); ++i) {
    const int id = mj_name2id(m, mjOBJ_JOINT, names[i]);
    if (id < 0) throw std::runtime_error("missing pose joint");
    const int address = m->jnt_qposadr[id];
    d->qpos[address] = angles[i];
    if (i == 0) yaw_address = address;
  }
  return yaw_address;
}
