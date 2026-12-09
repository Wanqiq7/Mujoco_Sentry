#include "static_scene.hpp"

namespace sentry {
bool has_static_scene(const mjModel* m) {
  if (!m->nflex || m->opt.integrator != mjINT_IMPLICITFAST || m->opt.enableflags || m->nplugin)
    return false;
  for (int f = 0; f < m->nflex; ++f) {
    if (!m->flex_rigid[f] || m->flex_interp[f] || m->flex_edgeequality[f]) return false;
    for (int v = m->flex_vertadr[f]; v < m->flex_vertadr[f] + m->flex_vertnum[f]; ++v)
      if (m->flex_vertbodyid[v] != 0) return false;
  }
  return true;
}
void forward_static_scene(mjModel* m, mjData* d) {
  // Suppress only invariant flex geometry during the normal position stage.
  // Rebuild contact constraints with the cached flexes restored before any
  // velocity/acceleration stage. This single-threaded model is owned by Session.
  auto count = m->nflex;
  m->nflex = 0;
  mj_fwdPosition(m, d);
  m->nflex = count;
  mj_collision(m, d);
  mj_makeConstraint(m, d);
  mj_island(m, d);
  mj_projectConstraint(m, d);
  mj_transmission(m, d);
  mj_sensorPos(m, d);
  mj_forwardSkip(m, d, mjSTAGE_POS, 0);
}
void step_static_scene(mjModel* m, mjData* d) {
  mj_checkPos(m, d);
  mj_checkVel(m, d);
  forward_static_scene(m, d);
  mj_checkAcc(m, d);
  mj_implicit(m, d);
}
}  // namespace sentry
