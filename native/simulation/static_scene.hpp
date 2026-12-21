#pragma once
#include <mujoco/mujoco.h>

#include <functional>

namespace sentry {
using ContactUpdate = std::function<void(const mjModel*, mjData*)>;
using PreIntegrateHook = std::function<void(const mjModel*, const mjData*)>;
// Fixed world flexes have invariant Cartesian vertices and collision BVHs.
// Cache only those arrays; all robot kinematics and contact/constraint stages
// still execute at every physics step. Call mj_forward once before using this path.
bool has_static_scene(const mjModel* model);
void forward_static_scene(mjModel* model, mjData* data, const ContactUpdate& update = {});
// The same implicit integration for ordinary scenes, rebuilding constraints
// after the caller sets per-contact tangents. With an empty update, use the
// native MuJoCo pipeline. Static flexes are
// cached only when has_static_scene permits it.
void forward_contact_scene(mjModel* model, mjData* data, const ContactUpdate& update);
// Reuse is valid only after a full forward at the same time, qpos and qvel,
// with unchanged model/contact configuration. Actuation/acceleration and their
// sensors always rerun for the new controls and applied forces before integration.
void step_contact_scene(mjModel* model, mjData* data, const ContactUpdate& update,
                        bool reuse_position_velocity = false,
                        const PreIntegrateHook& before_integrate = {});
// The caller exclusively owns model/data during this call, as for the static
// physics path. Hidden, world-fixed flexes need no per-frame display buffers.
void update_scene(mjModel* model, mjData* data, const mjvOption* option, const mjvPerturb* perturb,
                  mjvCamera* camera, int category, mjvScene* scene);
}  // namespace sentry
