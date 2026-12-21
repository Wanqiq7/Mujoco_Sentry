#include "static_scene.hpp"

#include <stdexcept>

namespace sentry {
namespace {
// Both call paths run on Session's owner thread. Restore model metadata before
// returning to sensors, rendering, callbacks, or the caller.
template <typename T>
struct ScopedValue {
  T& value;
  T original;
  ScopedValue(T& target, T replacement) : value(target), original(target) { value = replacement; }
  ~ScopedValue() { value = original; }
};

bool fixed_world_flexes(const mjModel* m) {
  for (int f = 0; f < m->nflex; ++f) {
    if (!m->flex_rigid[f] || m->flex_interp[f] || m->flex_edgeequality[f]) return false;
    for (int v = m->flex_vertadr[f]; v < m->flex_vertadr[f] + m->flex_vertnum[f]; ++v)
      if (m->flex_vertbodyid[v] != 0) return false;
  }
  return true;
}
}  // namespace

void update_scene(mjModel* m, mjData* d, const mjvOption* option, const mjvPerturb* perturb,
                  mjvCamera* camera, int category, mjvScene* scene) {
  // mjv_makeScene allocates the full buffers; restore the logical count when a
  // previously hidden flex is enabled again in the viewer options.
  scene->nflex = m->nflex;
  bool hidden = m->nflex > 0;
  for (int f = 0; f < m->nflex && hidden; ++f) hidden = !option->flexgroup[m->flex_group[f]];
  if (hidden && fixed_world_flexes(m)) {
    ScopedValue count(m->nflex, decltype(m->nflex){0});
    mjv_updateScene(m, d, option, perturb, camera, category, scene);
    scene->nflex = 0;
    return;
  }
  mjv_updateScene(m, d, option, perturb, camera, category, scene);
}
bool has_static_scene(const mjModel* m) {
  if (!m->nflex || m->opt.integrator != mjINT_IMPLICITFAST || m->opt.enableflags || m->nplugin ||
      mjcb_passive)
    return false;
  return fixed_world_flexes(m);
}
void forward_static_scene(mjModel* m, mjData* d, const ContactUpdate& update) {
  // Suppress only invariant flex geometry during the normal position stage.
  // Rebuild contact constraints with the cached flexes restored before any
  // velocity/acceleration stage. This single-threaded model is owned by Session.
  {
    ScopedValue count(m->nflex, decltype(m->nflex){0});
    mj_fwdPosition(m, d);
  }
  mj_collision(m, d);
  if (update) update(m, d);
  mj_makeConstraint(m, d);
  mj_island(m, d);
  mj_projectConstraint(m, d);
  mj_transmission(m, d);
  mj_sensorPos(m, d);
  {
    // mj_forward initially zeroed these invariant velocities. MuJoCo 4.1
    // otherwise rewrites every rigid edge here on every velocity stage.
    ScopedValue edges(m->nflexedge, decltype(m->nflexedge){0});
    mj_fwdVelocity(m, d);
  }
  mj_sensorVel(m, d);
  // The eligible path has no enable flags (including energy). Continue after
  // velocity so acceleration, controls, constraints and IMU stay up to date.
  mj_forwardSkip(m, d, mjSTAGE_VEL, 0);
}
void forward_contact_scene(mjModel* m, mjData* d, const ContactUpdate& update) {
  if (!update) {
    mj_forward(m, d);
    return;
  }
  if (has_static_scene(m)) {
    forward_static_scene(m, d, update);
    return;
  }
  mj_fwdPosition(m, d);
  update(m, d);
  mj_makeConstraint(m, d);
  mj_island(m, d);
  mj_projectConstraint(m, d);
  mj_transmission(m, d);
  mj_sensorPos(m, d);
  if (m->opt.enableflags & mjENBL_ENERGY) mj_energyPos(m, d);
  mj_fwdVelocity(m, d);
  mj_sensorVel(m, d);
  if (m->opt.enableflags & mjENBL_ENERGY) mj_energyVel(m, d);
  mj_forwardSkip(m, d, mjSTAGE_VEL, 0);
}
void step_contact_scene(mjModel* m, mjData* d, const ContactUpdate& update,
                        bool reuse_position_velocity, const PreIntegrateHook& before_integrate) {
  if (m->opt.integrator != mjINT_IMPLICITFAST && m->opt.integrator != mjINT_IMPLICIT)
    throw std::runtime_error("Omni wheel contacts require an implicit integrator");
  if (!update) {
    if (before_integrate) {
      mj_step1(m, d);
      before_integrate(m, d);
      mj_step2(m, d);
    } else {
      mj_step(m, d);
    }
    return;
  }
  mj_checkPos(m, d);
  mj_checkVel(m, d);
  if (reuse_position_velocity)
    mj_forwardSkip(m, d, mjSTAGE_VEL, 0);
  else
    forward_contact_scene(m, d, update);
  mj_checkAcc(m, d);
  if (before_integrate) before_integrate(m, d);
  mj_implicit(m, d);
}
}  // namespace sentry
