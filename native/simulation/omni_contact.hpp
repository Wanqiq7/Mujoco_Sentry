#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <vector>

namespace sentry {
// Rolling radius from the CAD's two roller rows.
inline constexpr double kWheelRadius = .06298;
inline constexpr double kRollerEnvelopeOffset = .0145;
inline constexpr double kRollerEnvelopeHalfWidth = .019;
// Reorient wheel contacts before constraint construction to model rollers.
class OmniContact {
 public:
  OmniContact(mjModel* model, const std::array<int, 4>& bodies,
              const std::array<int, 4>& dofs, double rolling_friction, double lateral_friction);
  void prepare(const mjModel* model, mjData* data) const;
  void measure(const mjModel* model, const mjData* data, int chassis, double* contact);

 private:
  int wheel_for(const mjContact& contact) const;
  std::array<int, 4> bodies_, dofs_, joints_;
  std::vector<int> geom_wheels_;
  double rolling_friction_, lateral_friction_;
  std::vector<double> jacobian_;
};
}  // namespace sentry
