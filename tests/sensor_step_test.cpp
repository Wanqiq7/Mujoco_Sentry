#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "app.hpp"
#include "omni_contact.hpp"
#include "static_scene.hpp"

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
double seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
double compare(const mjtNum* actual, const mjtNum* expected, int count, const char* name) {
  double worst = 0;
  for (int i = 0; i < count; ++i) {
    const double error = std::abs(actual[i] - expected[i]);
    if (!std::isfinite(error) || error > 1e-7 * (1 + std::abs(expected[i]))) {
      std::cerr << name << '[' << i << "] actual=" << actual[i] << " expected=" << expected[i]
                << " error=" << error << '\n';
      throw std::runtime_error("Cached step differs from full step + forward");
    }
    worst = std::max(worst, error);
  }
  return worst;
}
}  // namespace

int main(int argc, char** argv) try {
  mjcb_time = seconds;
  auto options = sentry::options(argc, argv);
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  sim.freeze_patrol(true);
  sim.command_body(0, 0, 0);
  auto* m = sim.model();
  auto* d = sim.data();
  std::unique_ptr<mjData, decltype(&mj_deleteData)> reference(mj_copyData(nullptr, m, d),
                                                              mj_deleteData);
  std::array<int, 4> bodies{}, dofs{};
  const char* wheels[] = {"RF_Wheel", "LF_Wheel", "LB_Wheel", "RB_Wheel"};
  for (int i = 0; i < 4; ++i) {
    bodies[i] = mj_name2id(m, mjOBJ_BODY, wheels[i]);
    dofs[i] =
        m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, ("360_joint" + std::to_string(i + 1)).c_str())];
  }
  sentry::OmniContact contact(m, bodies, dofs, options.config.mu_long, options.config.mu_lat,
                              options.config.rolling_resistance);
  auto update = [&](const mjModel* model, mjData* data) { contact.prepare(model, data); };
  double worst_sensor_error = 0;
  int reused = 0;
  for (int tick = 0; tick < 800; ++tick) {
    bool changed = false;
    if (tick == 100 || tick == 500) {
      // Model/data remain public for diagnostics. A changed state must miss the cache.
      d->qpos[0] += .002;
      d->qvel[0] += .01;
      reference->qpos[0] = d->qpos[0];
      reference->qvel[0] = d->qvel[0];
      changed = true;
    }
    if (tick == 200) sim.posture(sentry::kCadNormalYaw, 0, 0, 0);
    if (tick == 300) sim.command_body(.1, .05, .2);
    if (tick == 400) {
      sim.reset();
      sim.freeze_patrol(true);
      sim.command_body(0, 0, 0);
      mj_copyData(reference.get(), m, d);
      changed = true;
    }
    if (tick == 600) {
      m->opt.tolerance *= 2;
      changed = true;
    }
    if (tick == 650) {
      mjcb_contactfilter = [](const mjModel*, mjData*, int, int) { return 1; };
      changed = true;
    }
    if (tick == 651) {
      mjcb_contactfilter = nullptr;
      changed = true;
    }
    const double before = d->time;
    const int position_calls = d->timer[mjTIMER_POSITION].number;
    sim.step_with_sensors();
    // Both pipelines share the scene cache. Check actual ground support after
    // settling on initial startup and again after the reset at tick 400.
    if (tick == 199 || tick == 599) {
      const auto sample = sim.sample();
      require(d->qpos[2] > options.config.spawn_z - .05, "Fell through terrain after spawn");
      require(*std::min_element(sample.normal.begin(), sample.normal.end()) > 0,
              "Missing wheel support after settling");
    }
    const int positions = d->timer[mjTIMER_POSITION].number - position_calls;
    if (tick > 0 && !changed) {
      require(positions == 1, "Expected only one position/collision pipeline per sensor step");
      ++reused;
    } else {
      require(positions == 2, "Changed or unsupported state reused stale position stages");
    }
    require(std::abs(d->time - before - .001) < 1e-12, "Physics step changed from 1 ms");
    // Use the actual firmware outputs as inputs to the old two-forward pipeline.
    // This tests physics, fresh IMU and contact outputs without a second firmware runtime.
    mju_copy(reference->ctrl, d->ctrl, m->nu);
    mju_copy(reference->qfrc_applied, d->qfrc_applied, m->nv);
    sentry::step_contact_scene(m, reference.get(), update);
    sentry::forward_contact_scene(m, reference.get(), update);
    compare(d->qpos, reference->qpos, m->nq, "qpos");
    compare(d->qvel, reference->qvel, m->nv, "qvel");
    compare(d->qacc, reference->qacc, m->nv, "qacc");
    worst_sensor_error = std::max(worst_sensor_error, compare(d->sensordata, reference->sensordata,
                                                              m->nsensordata, "sensor"));
    require(d->ncon == reference->ncon, "Contact count changed");
    require(d->nefc == reference->nefc, "Constraint count changed");
    compare(d->efc_force, reference->efc_force, d->nefc, "constraint force");
    require(std::abs(d->time - reference->time) < 1e-12, "Reference timestamp differs");
  }
  std::cout << "800 fixed 1 ms steps: " << reused
            << " reused position stages; max sensor error=" << worst_sensor_error
            << "; external state changes, posture and reset passed\n";
  return 0;
} catch (const std::exception& error) {
  std::cerr << "sensor-step: " << error.what() << '\n';
  return 1;
}
