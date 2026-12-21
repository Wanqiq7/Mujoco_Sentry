#include <mujoco/mujoco.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <iostream>
#include <memory>

namespace {
constexpr char kDrop[] = R"(
<mujoco>
  <option timestep="0.001" gravity="0 0 -9.81" integrator="Euler"/>
  <worldbody>
    <body pos="0 0 2">
      <joint type="slide" axis="0 0 1"/>
      <geom type="sphere" size="0.05" mass="1"/>
    </body>
  </worldbody>
</mujoco>)";
}  // namespace

int main() {
  char error[1024]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(kDrop, nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!spec) {
    std::cerr << error << '\n';
    return 1;
  }
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_compile(spec.get(), nullptr),
                                                            mj_deleteModel);
  if (!model) {
    std::cerr << mjs_getError(spec.get()) << '\n';
    return 1;
  }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> ball(mj_makeData(model.get()), mj_deleteData);
  if (!ball) return 1;

  // The test supplies a private Unix sequenced-packet socket as stdin.
  for (;;) {
    char request[2];
    const auto n = recv(STDIN_FILENO, request, sizeof(request), 0);
    if (n < 0 && errno == EINTR) continue;
    if (n < 0) return 1;
    if (n == 0) return 0;
    if (n != 1) return 2;
    if (request[0] == '+') {
      mj_step(model.get(), ball.get());
    } else if (request[0] != '?') {
      return 2;
    }

    char sample[128];
    const int size = std::snprintf(sample, sizeof(sample), "%.17g %.17g %.17g", ball->time,
                                   model->body_pos[5] + ball->qpos[0], ball->qvel[0]);
    if (size <= 0 || size >= static_cast<int>(sizeof(sample))) return 1;
    if (send(STDIN_FILENO, sample, size, MSG_NOSIGNAL) != size) return 1;
  }
}
