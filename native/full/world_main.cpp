#include <fcntl.h>
#include <spawn.h>
#include <sys/poll.h>
#include <sys/wait.h>
#include <tinyxml2.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

#include "model.hpp"
#include "model_additions.hpp"
#include "omni_contact.hpp"
#include "plant.hpp"
#include "process.hpp"
#include "static_scene.hpp"

extern char** environ;
namespace fs = std::filesystem;
namespace {
int id(const mjModel* model, mjtObj type, const std::string& name) {
  int n = mj_name2id(model, type, name.c_str());
  if (n < 0) throw std::runtime_error("Missing " + name);
  return n;
}
}  // namespace

int main(int argc, char** argv) try {
  const auto bin = fs::canonical("/proc/self/exe").parent_path();
  const auto share = bin.parent_path() / "share/sentry-full";
  fs::path assets = share / "assets", wiring = share / "virtual_mc02.yaml", csv, script;
  fs::path firmware = bin / "sentry-firmware";
  uint64_t steps = 5000;
  double pace = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    if (option == "--help") {
      std::cout << "sentry-full-sim --assets DIR --wiring YAML --csv FILE "
                   "[--steps N] [--receiver-script YAML] [--pace FACTOR]\n";
      return 0;
    }
    if (i + 1 == argc) throw std::runtime_error("Missing value for " + option);
    const std::string value = argv[++i];
    if (option == "--assets")
      assets = fs::absolute(value);
    else if (option == "--wiring")
      wiring = fs::absolute(value);
    else if (option == "--csv")
      csv = fs::absolute(value);
    else if (option == "--firmware")
      firmware = fs::absolute(value);
    else if (option == "--receiver-script")
      script = fs::absolute(value);
    else if (option == "--steps")
      steps = std::stoull(value);
    else if (option == "--pace")
      pace = std::stod(value);
    else
      throw std::runtime_error("Unknown option: " + option);
  }
  if (assets.empty() || wiring.empty() || csv.empty() || !std::isfinite(pace) || pace < 0)
    throw std::runtime_error("Required: --assets DIR --wiring YAML --csv FILE; pace >= 0");
  if (fs::exists(csv)) throw std::runtime_error("Output already exists: " + csv.string());
  struct InputEvent {
    uint64_t step;
    bool online;
    int sc;
  };
  std::vector<InputEvent> events;
  if (!script.empty())
    for (const auto& item : YAML::LoadFile(script))
      events.push_back({item["step"].as<uint64_t>(), item["online"].as<bool>(true),
                        item["switch-c"].as<int>(1024)});
  for (size_t i = 0; i < events.size(); ++i)
    if ((i && events[i].step <= events[i - 1].step) ||
        (events[i].sc != 353 && events[i].sc != 1024 && events[i].sc != 1694))
      throw std::runtime_error("Receiver events require sorted steps and valid switch positions");
  fs::create_directories(csv.parent_path());
  char pattern[] = "/tmp/sentry-full-XXXXXX";
  const char* path = mkdtemp(pattern);
  if (!path) throw std::runtime_error("Cannot create model directory");
  struct Temp {
    fs::path p;
    ~Temp() {
      std::error_code ec;
      fs::remove_all(p, ec);
    }
  } temp{path};
  const auto xml = temp.p / "robot.xml";
  sentry::build_model(assets, assets / "cad", xml, false, {}, assets / "worlds/flat.xml");
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model) throw std::runtime_error(error);
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
  mj_resetDataKeyframe(model.get(), data.get(), 0);
  if (std::abs(model->opt.timestep - .001) > 1e-12)
    throw std::runtime_error("Full runtime requires a 1 ms model step");
  std::array<int, 4> bodies{}, dofs{};
  for (int i = 0; i < 4; ++i) {
    bodies[i] =
        id(model.get(), mjOBJ_BODY, std::array{"RF_Wheel", "LF_Wheel", "LB_Wheel", "RB_Wheel"}[i]);
    dofs[i] = model->jnt_dofadr[id(model.get(), mjOBJ_JOINT, "360_joint" + std::to_string(i + 1))];
  }
  sentry::OmniContact contacts(model.get(), bodies, dofs, .8, .02, .005);
  auto update = [&](const mjModel* m, mjData* d) { contacts.prepare(m, d); };
  sentry::forward_contact_scene(model.get(), data.get(), update);
  sentry::full::Plant plant(model.get(), data.get(), wiring);
  sentry::full::Process application(firmware);
  std::ofstream output(csv);
  if (!output) throw std::runtime_error("Cannot open CSV");
  output << std::setprecision(17);
  output << "time,tasks,can_tx,x,y,z,left_rpm,right_rpm,feeder_angle,left_torque,right_torque,"
            "feeder_torque\n";
  bool online = true;
  int sc = 1024;
  size_t event = 0;
  const auto start = std::chrono::steady_clock::now();
  const auto rotor_speed = [&](const char* joint) {
    return data->qvel[model->jnt_dofadr[id(model.get(), mjOBJ_JOINT, joint)]] * 30 / M_PI;
  };
  for (uint64_t step = 0; step < steps; ++step) {
    while (event < events.size() && events[event].step == step) {
      online = events[event].online;
      sc = events[event].sc;
      ++event;
    }
    auto reply = application.exchange(plant.sense(step, online, sc));
    plant.actuate(reply);
    sentry::step_contact_scene(model.get(), data.get(), update);
    sentry::forward_contact_scene(model.get(), data.get(), update);
    for (int i = 0; i < model->nq; ++i)
      if (!std::isfinite(data->qpos[i])) throw std::runtime_error("Non-finite physics state");
    output << data->time << ',' << reply.task_count << ',' << reply.can_count << ','
           << data->qpos[0] << ',' << data->qpos[1] << ',' << data->qpos[2] << ','
           << rotor_speed("rotor_left") << ',' << rotor_speed("rotor_right") << ','
           << data->qpos[model->jnt_qposadr[id(model.get(), mjOBJ_JOINT, "feeder")]] << ','
           << data->ctrl[id(model.get(), mjOBJ_ACTUATOR, "rotor_left_torque")] << ','
           << data->ctrl[id(model.get(), mjOBJ_ACTUATOR, "rotor_right_torque")] << ','
           << data->ctrl[id(model.get(), mjOBJ_ACTUATOR, "feeder_torque")] << '\n';
    if (pace > 0)
      std::this_thread::sleep_until(
          start + std::chrono::microseconds(static_cast<int64_t>((step + 1) * 1000 / pace)));
  }
  application.finish();
  if (!output) throw std::runtime_error("Failed to write CSV");
  std::cout << "Completed " << steps << " full-application locksteps: " << csv << '\n';
  return 0;
} catch (const std::exception& e) {
  std::cerr << "full simulation: " << e.what() << '\n';
  return 1;
}
