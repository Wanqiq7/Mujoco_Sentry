#pragma once
#include <mujoco/mujoco.h>

namespace sentry {
// Fixed world flexes have invariant Cartesian vertices and collision BVHs.
// Cache only those arrays; all robot kinematics and contact/constraint stages
// still execute at every substep. Call mj_forward once before using this path.
bool has_static_scene(const mjModel* model);
void forward_static_scene(mjModel* model, mjData* data);
void step_static_scene(mjModel* model, mjData* data);
}  // namespace sentry
