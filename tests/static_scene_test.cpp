#include "static_scene.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
int main(int argc, char** argv) {
  const char* xml = R"(<mujoco>
    <option timestep=".0001" integrator="implicitfast"/>
    <worldbody>
      <flexcomp name="floor" type="direct" dim="2" rigid="true" point="-2 -2 0 2 -2 0 2 2 0 -2 2 0" element="0 1 2 0 2 3" radius=".0005"/>
      <body pos="0 0 .13"><freejoint/><geom type="sphere" size=".1" mass="1"/><site name="imu"/></body>
    </worldbody>
    <sensor><accelerometer site="imu"/></sensor>
  </mujoco>)";
  char error[1024]{};
  mjModel* reference = nullptr;
  if (argc == 2) {
    reference = mj_loadXML(argv[1], nullptr, error, sizeof(error));
    if (!reference) throw std::runtime_error(error);
  } else {
    mjSpec* spec = mj_parseXMLString(xml, nullptr, error, sizeof(error));
    if (!spec) throw std::runtime_error(error);
    reference = mj_compile(spec, nullptr);
    if (!reference) throw std::runtime_error(mjs_getError(spec));
    mj_deleteSpec(spec);
  }
  mjModel* cached = mj_copyModel(nullptr, reference);
  mjData* a = mj_makeData(reference);
  mjData* b = mj_makeData(cached);
  if (argc == 2) {
    for (auto* d : {a, b}) { d->qpos[0] = 4.6; d->qpos[1] = 7.3; d->qpos[2] = .01; }
  }
  mj_forward(reference, a); mj_forward(cached, b);
  if (!sentry::has_static_scene(cached)) throw std::runtime_error("cache ineligible");
  double difference = 0;
  int contacts = 0;
  for (int i = 0; i < (argc == 2 ? 100 : 3000); ++i) {
    a->qfrc_applied[0] = b->qfrc_applied[0] = 2 * std::sin(i*.01);
    mj_step(reference, a); sentry::step_static_scene(cached, b);
    for (int j = 0; j < reference->nq; ++j) difference = std::max(difference, std::abs(a->qpos[j]-b->qpos[j]));
    for (int j = 0; j < reference->nv; ++j) difference = std::max(difference, std::abs(a->qvel[j]-b->qvel[j]));
    for (int j = 0; j < reference->nsensordata; ++j) difference = std::max(difference, std::abs(a->sensordata[j]-b->sensordata[j]));
    if (a->ncon != b->ncon) throw std::runtime_error("different contacts");
    contacts += b->ncon;
  }
  std::cout << "max state/sensor difference " << difference << ", contact samples " << contacts << std::endl;
  if (difference > 1e-12 || !contacts) throw std::runtime_error("cached scene differs from MuJoCo reference");
  mj_deleteData(a); mj_deleteData(b); mj_deleteModel(reference); mj_deleteModel(cached);
}
