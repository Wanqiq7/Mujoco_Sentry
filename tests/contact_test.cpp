#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
extern "C" void contact_forces(const double*, const double*, const double*, const double*,
                               const double*, const double*, const int*, const int*, int,
                               const double*, double*);
int main() try {
  std::array<double, 45> rot{};
  std::array<double, 15> pos{}, com{}, root{};
  std::array<double, 30> velocity{};
  double speed[4]{}, out[22]{};
  const int bodies[]{1, 2, 3, 4}, dofs[]{0, 1, 2, 3};
  double params[]{.1, .9, .05, 10000, 200, .01, .01, 100, 0, 3, 2, 3, 2, 0, 0};
  for (int i = 0; i < 5; ++i) rot[9 * i] = rot[9 * i + 4] = rot[9 * i + 8] = 1;
  for (int i = 1; i < 5; ++i) pos[3 * i + 2] = .099;
  contact_forces(rot.data(), pos.data(), com.data(), root.data(), velocity.data(), speed, bodies,
                 dofs, 0, params, out);
  if (std::abs(out[2] - 40) > 1e-8)
    throw std::runtime_error("Four stationary contacts must support 40 N at 1 mm penetration");
  // Translating all world origins must preserve the contact wrench about chassis COM.
  auto before = std::to_array(out);
  for (int i = 0; i < 5; ++i) {
    pos[3 * i] += 7;
    com[3 * i] += 7;
    root[3 * i] += 7;
  }
  contact_forces(rot.data(), pos.data(), com.data(), root.data(), velocity.data(), speed, bodies,
                 dofs, 0, params, out);
  for (int i = 0; i < 22; ++i)
    if (std::abs(out[i] - before[i]) > 1e-9)
      throw std::runtime_error("Contact wrench depends on world origin");
  // Root subtree COM is the reference of cvel: changing that reference together
  // with its linear velocity must preserve every force, torque and slip.
  velocity[2] = 2;
  velocity[4] = -14;
  contact_forces(rot.data(), pos.data(), com.data(), root.data(), velocity.data(), speed, bodies,
                 dofs, 0, params, out);
  before = std::to_array(out);
  root[0] += 2;
  velocity[4] += 4;
  contact_forces(rot.data(), pos.data(), com.data(), root.data(), velocity.data(), speed, bodies,
                 dofs, 0, params, out);
  for (int i = 0; i < 22; ++i)
    if (std::abs(out[i] - before[i]) > 1e-8)
      throw std::runtime_error("cvel subtree COM conversion changed contact physics");
  std::cout << "Contact normal force and spatial reference invariance passed\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
