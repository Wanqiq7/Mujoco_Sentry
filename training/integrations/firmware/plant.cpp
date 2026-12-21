#include "plant.hpp"

#include <cmath>
#include <stdexcept>

Plant::Plant(const std::string& path, Calibration calibration) : calibration_(calibration) {
  char error[1024]{};
  model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
  if (!model) throw std::runtime_error(error);
  data = mj_makeData(model);
  mj_resetDataKeyframe(model, data, 0);
  const int joint = mj_name2id(model, mjOBJ_JOINT, calibration.joint);
  site_ = mj_name2id(model, mjOBJ_SITE, calibration.site);
  if (joint < 0 || site_ < 0) throw std::runtime_error("Missing calibrated joint or IMU site");
  qadr_ = model->jnt_qposadr[joint];
  vadr_ = model->jnt_dofadr[joint];
  mj_forward(model, data);
}
Plant::~Plant() {
  mj_deleteData(data);
  mj_deleteModel(model);
}
std::array<float, 4> Plant::Sense() const {
  const auto* r = data->site_xmat + site_ * 9;
  const float theta = static_cast<float>(calibration_.control_pitch_sign *
                                         std::atan2(-r[6], std::hypot(r[0], r[3])));
  mjtNum velocity[6];
  mj_objectVelocity(model, data, mjOBJ_SITE, site_, velocity, 1);
  const float roll = static_cast<float>(std::atan2(r[7], r[8]));
  return {theta,
          static_cast<float>(calibration_.joint_sign * (data->qpos[qadr_] - calibration_.cad_zero)),
          static_cast<float>(calibration_.control_pitch_sign * velocity[1] * std::cos(roll) +
                             velocity[2] * std::sin(roll)),
          static_cast<float>(calibration_.joint_sign * data->qvel[vadr_])};
}
void Plant::Step(float torque_nm) {
  data->ctrl[0] = calibration_.joint_sign * torque_nm;
  mj_step(model, data);
  mj_forward(model, data);
}
