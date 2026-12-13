#pragma once

#include <fcntl.h>
#include <mujoco/mujoco.h>
#include <unistd.h>

#include <filesystem>
#include <memory>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace sentry {
// Borrowed from the process that owns the reset loop. The first epoch compiles
// the XML at its original location (including relative assets) and seals an MJB
// before Session changes the model. Subsequent epochs only read that image.
struct StartupModel {
  int fd = -1;

  bool ready() const {
    if (fd < 0) return false;
    const int seals = fcntl(fd, F_GET_SEALS);
    if (seals < 0) throw std::system_error(errno, std::generic_category(), "Model snapshot");
    return seals & F_SEAL_WRITE;
  }

  std::string path() const {
    // The optional renderer runs in a separate process with its own fd table.
    return "/proc/" + std::to_string(getpid()) + "/fd/" + std::to_string(fd);
  }

  using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
  Model load(const std::filesystem::path& xml) const {
    if (ready()) {
      Model model(mj_loadModel(path().c_str(), nullptr), mj_deleteModel);
      if (!model) throw std::runtime_error("Cannot restore the startup model");
      return model;
    }
    char error[2048]{};
    Model model(mj_loadXML(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
    if (!model) throw std::runtime_error(error);
    if (fd < 0) return model;
    Model embedded(mj_embedAssets(model.get(), error, sizeof(error)), mj_deleteModel);
    if (!embedded) throw std::runtime_error(error);
    mj_saveModel(embedded.get(), path().c_str(), nullptr, 0);
    if (!std::cmp_equal(std::filesystem::file_size(path()), mj_sizeModel(embedded.get())))
      throw std::runtime_error("Incomplete startup model snapshot");
    if (fcntl(fd, F_ADD_SEALS, F_SEAL_WRITE | F_SEAL_GROW | F_SEAL_SHRINK) < 0)
      throw std::system_error(errno, std::generic_category(), "Cannot seal the startup model");
    return embedded;
  }
};
}  // namespace sentry
