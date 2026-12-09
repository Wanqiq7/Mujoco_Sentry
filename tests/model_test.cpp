#include "model.hpp"

#include <mujoco/mujoco.h>
#include <tinyxml2.h>

#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
namespace fs = std::filesystem;
void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
int main(int argc, char** argv) try {
  check(argc == 3, "assets and output required");
  fs::path assets = argv[1], output = argv[2];
  fs::create_directories(output);
  sentry::build_model(assets, assets / "cad", output / "generated.xml");
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML((output / "generated.xml").c_str(), nullptr, error, sizeof(error)),
      mj_deleteModel);
  check(bool(model), error);
  check(model->nq == 17 && model->nv == 16 && model->nu == 8, "CAD assembly dimensions changed");
  double mass = 0;
  for (int i = 0; i < model->nbody; ++i) mass += model->body_mass[i];
  check(std::abs(mass - 17.73711361) < 1e-6, "CAD total mass changed");
  check(model->neq == 2, "mimic constraints missing");
  check(mj_name2id(model.get(), mjOBJ_SITE, "muzzle_tip") >= 0, "boresight missing");
  check(mj_name2id(model.get(), mjOBJ_GEOM, "ramp_main") >= 0, "terrain missing");
  std::cout << "CAD model generation and loading passed\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
