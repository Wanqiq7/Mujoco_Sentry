#include "omni_contact.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace sentry {
OmniContact::OmniContact(mjModel* m, const std::array<int, 4>& bodies,
                         const std::array<int, 4>& dofs, double rolling_friction,
                         double lateral_friction)
    : bodies_(bodies),
      dofs_(dofs),
      geom_wheels_(m->ngeom, -1),
      rolling_friction_(rolling_friction),
      lateral_friction_(lateral_friction),
      jacobian_(3 * m->nv) {
  const char* names[] = {"RF_Wheel_contact", "LF_Wheel_contact", "LB_Wheel_contact",
                         "RB_Wheel_contact"};
  for (int i = 0; i < 4; ++i) {
    const int geom = mj_name2id(m, mjOBJ_GEOM, names[i]);
    if (geom < 0 || m->geom_bodyid[geom] != bodies[i] || m->geom_type[geom] != mjGEOM_ELLIPSOID)
      throw std::runtime_error("Expected ellipsoid wheel contact; regenerate with --rebuild-xml: " +
                               std::string(names[i]));
    joints_[i] = m->body_jntadr[bodies[i]];
    for (int g = 0; g < m->ngeom; ++g)
      if (m->geom_bodyid[g] == bodies[i] && m->geom_contype[g]) geom_wheels_[g] = i;
  }
}

int OmniContact::wheel_for(const mjContact& c) const {
  for (int g : c.geom)
    if (g >= 0 && geom_wheels_[g] >= 0) return geom_wheels_[g];
  return -1;
}

void OmniContact::prepare(const mjModel*, mjData* d) const {
  for (int i = 0; i < d->ncon; ++i) {
    auto& c = d->contact[i];
    const int wheel = wheel_for(c);
    if (wheel < 0) continue;
    const auto* axis = d->xaxis + 3 * joints_[wheel];
    mjtNum rolling[3];
    mju_cross(rolling, axis, c.frame);
    // A contact on the axial end face has no distinguished rolling tangent.
    // Keep its geometric frame, using roller friction in both directions.
    c.dim = 3;
    c.friction[0] = c.friction[1] = lateral_friction_;
    if (mju_normalize3(rolling) < 1e-8) continue;
    mju_copy3(c.frame + 3, rolling);
    mju_cross(c.frame + 6, c.frame, rolling);
    c.friction[0] = rolling_friction_;
  }
}

void OmniContact::measure(const mjModel* m, const mjData* d, int chassis, double* out) {
  std::fill(out, out + 22, 0.);
  for (int i = 0; i < d->ncon; ++i) {
    const auto& c = d->contact[i];
    const int wheel = wheel_for(c);
    if (wheel < 0 || c.efc_address < 0) continue;
    mjtNum force[6], world_force[3], offset[3], torque[3];
    mj_contactForce(m, d, i, force);
    const double sign = c.geom[0] >= 0 && geom_wheels_[c.geom[0]] == wheel ? -1 : 1;
    for (int k = 0; k < 3; ++k) {
      world_force[k] =
          sign * (force[0] * c.frame[k] + force[1] * c.frame[3 + k] + force[2] * c.frame[6 + k]);
      offset[k] = c.pos[k] - d->xipos[3 * chassis + k];
      out[k] += world_force[k];
    }
    mju_cross(torque, offset, world_force);
    for (int k = 0; k < 3; ++k) out[3 + k] += torque[k];
    const double normal = std::max(0., force[0]);
    out[14 + wheel] += normal;
    // Project traction onto the drive tangent.
    mjtNum rolling[3];
    mju_cross(rolling, d->xaxis + 3 * joints_[wheel], c.frame);
    mju_normalize3(rolling);
    out[18 + wheel] -= sign * mju_dot3(world_force, rolling);
    mj_jac(m, d, jacobian_.data(), nullptr, c.pos, bodies_[wheel]);
    double speed = 0;
    for (int k = 0; k < 3; ++k)
      for (int j = 0; j < m->nv; ++j)
        speed += rolling[k] * jacobian_[k * m->nv + j] * d->qvel[j];
    out[10 + wheel] -=
        sign * normal * speed / std::max(std::abs(d->qvel[dofs_[wheel]] * kWheelRadius), .05);
    for (int k = 0; k < 3; ++k) offset[k] = c.pos[k] - d->xanchor[3 * joints_[wheel] + k];
    mju_cross(torque, offset, world_force);
    out[6 + wheel] += mju_dot3(torque, d->xaxis + 3 * joints_[wheel]);
  }
  for (int i = 0; i < 4; ++i)
    if (out[14 + i] > 0) out[10 + i] /= out[14 + i];
}
}  // namespace sentry
