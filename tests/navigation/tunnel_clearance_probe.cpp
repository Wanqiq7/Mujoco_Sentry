// Isolated inputs for the roof survey. No ROS nodes.
#include <cmath>
#include <iomanip>
#include <iostream>

#include "app.hpp"
#include "probe_pose.hpp"

int main(int argc, char** argv) try {
  if (argc < 3) throw std::invalid_argument("expected wheel variant and speed before simulator flags");
  const bool old = std::string_view(argv[1]) == "historical";
  const bool closed = std::string_view(argv[1]) == "closed-loop";
  if (!old && !closed && std::string_view(argv[1]) != "current")
    throw std::invalid_argument("expected current, historical or closed-loop");
  const auto speed = closed ? 0. : std::stod(argv[2]);
  const int steps = closed ? std::stoi(argv[2]) : 3000;
  auto options = sentry::options(argc - 2, argv + 2);
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  auto* m = sim.model();
  auto* d = sim.data();
  if (old) {
    // Isolate only the XML wheel compliance change. Keep rolling resistance,
    // controllers, geometry, mesh and all other model parameters identical.
    for (const char* part : {"RF_Wheel_contact", "LF_Wheel_contact", "LB_Wheel_contact",
                             "RB_Wheel_contact"}) {
      int i = mj_name2id(m, mjOBJ_GEOM, part);
      if (i < 0) throw std::runtime_error("missing wheel");
      m->geom_priority[i] = 0;
      m->geom_solref[mjNREF * i] = .008;
      double values[]{.92, .98, .002};
      mju_copy3(m->geom_solimp + mjNIMP * i, values);
    }
  }
  const int wheel = mj_name2id(m, mjOBJ_GEOM, "RF_Wheel_contact");
  if (wheel < 0) throw std::runtime_error("unexpected model");
  std::cout << "wheel " << argv[1] << ' ' << m->geom_priority[wheel] << ' '
            << m->geom_solref[mjNREF * wheel];
  for (int j = 0; j < mjNIMP; ++j) std::cout << ' ' << m->geom_solimp[mjNIMP * wheel + j];
  std::cout << '\n';
  const int yaw_address = set_probe_pose(m, d, {});
  sim.forward();
  sim.freeze_patrol(true);
  std::cout << std::setprecision(17);
  for (int step = 0; step < steps; ++step) {
    sim.posture(0, 0, 0, 0);
    if (!closed) {
      sim.command(step < 700 ? 0 : speed, 0);
    } else if (step < 700) {
      sim.command_body(0, 0, 0);
    } else if (step % 20 == 0) {
      // Drive every 20 simulation ms. EOF marks arrival at the test boundary.
      const auto* q = d->qpos + 3;
      const auto yaw = std::atan2(2 * (q[0]*q[3] + q[1]*q[2]), 1 - 2 * (q[2]*q[2] + q[3]*q[3]));
      std::cerr << "control " << std::setprecision(16) << step << ' ' << d->qpos[0] << ' '
                << d->qpos[1] << ' ' << yaw << ' ' << d->qpos[yaw_address] << ' '
                << d->qvel[0] << ' ' << d->qvel[1] << std::endl;
      double vx, vy, wz;
      if (!(std::cin >> vx >> vy >> wz)) break;
      sim.command_body(vx, vy, wz);
    }
    // Save the exact configuration used by the collision solver for step i.
    std::cout << "pose " << step;
    for (int i = 0; i < m->nq; ++i) std::cout << ' ' << d->qpos[i];
    std::cout << '\n';
    sim.step();
  }
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
