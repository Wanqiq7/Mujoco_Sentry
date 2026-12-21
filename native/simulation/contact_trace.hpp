#pragma once

#include <fcntl.h>
#include <mujoco/mujoco.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <system_error>

#include "convoy.hpp"

namespace sentry {
// Optional evidence stream. No contact callbacks, forward passes or changes to
// solver state. Each session gets its own file, including process-based resets.
class ContactTrace {
 public:
  explicit ContactTrace(const mjModel* m) {
    const auto* directory = std::getenv("SENTRY_CONTACT_DIR");
    if (!directory || !*directory) return;
    if (mj_name2id(m, mjOBJ_NUMERIC, "convoy_start") >= 0) {
      for (size_t i = 0; i < cart_names.size(); ++i) {
        carts_[i] = mj_name2id(m, mjOBJ_BODY, (std::string(cart_names[i]) + "_cart").c_str());
        if (carts_[i] < 0) throw std::runtime_error("Missing convoy body");
      }
      auto path = (std::filesystem::path(directory) / "convoy-XXXXXX.csv").string();
      const int fd = mkostemps(path.data(), 4, O_CLOEXEC);
      if (fd < 0) throw std::system_error(errno, std::generic_category(), path);
      convoy_.reset(fdopen(fd, "w"));
      if (!convoy_) {
        close(fd);
        throw std::runtime_error("Cannot open convoy trace");
      }
      std::fprintf(convoy_.get(),
                   "t,x,y,red_x,red_y,blue_x,blue_y,cyan_x,cyan_y,orange_x,orange_y,primary_mask,"
                   "cart_mask,incomplete\n");
      return;
    }
    auto path = (std::filesystem::path(directory) / "contacts-XXXXXX.tsv").string();
    const int fd = mkostemps(path.data(), 4, O_CLOEXEC);
    if (fd < 0) throw std::system_error(errno, std::generic_category(), path);
    stream_.reset(fdopen(fd, "w"));
    if (!stream_) {
      const int error = errno;
      close(fd);
      throw std::system_error(error, std::generic_category(), path);
    }
    if (mj_name2id(m, mjOBJ_NUMERIC, "red_motion") >= 0) {
      poses_.reset(std::fopen((std::filesystem::path(directory) / "poses.csv").c_str(), "wx"));
      if (!poses_) throw std::runtime_error("Cannot open dual robot pose trace");
    }
    auto* out = stream_.get();
    std::fprintf(out, "period_s\t%.17g\n", m->opt.timestep);
    for (int i = 0; i < m->ngeom; ++i) {
      if (!m->geom_contype[i] && !m->geom_conaffinity[i]) continue;
      const char* name = mj_id2name(m, mjOBJ_GEOM, i);
      std::fprintf(out, "geom\t%d\t%s\t%d\t%d\n", i, name ? name : "-", m->geom_contype[i],
                   m->geom_conaffinity[i]);
    }
    for (int i = 0; i < m->nflex; ++i) {
      const char* name = mj_id2name(m, mjOBJ_FLEX, i);
      std::fprintf(out, "flex\t%d\t%s\t%d\t%d\t%.17g\n", i, name ? name : "-", m->flex_contype[i],
                   m->flex_conaffinity[i], m->flex_radius[i]);
    }
  }

  void end_round(uint64_t ticks) {
    if (convoy_) std::fprintf(convoy_.get(), "#end,%llu\n", (unsigned long long)ticks);
    if (stream_)
      std::fprintf(stream_.get(), "end\t%u\t%llu\n", round_++, (unsigned long long)ticks);
  }

  // mj_implicit advances qpos and time but leaves the solved contacts in
  // place. Record before step_with_sensors refreshes them at the next pose.
  void record(const mjModel* m, const mjData* d, uint64_t tick) {
    if (auto* file = convoy_.get()) {
      unsigned primary = 0, other = 0;
      for (int j = 0; j < d->ncon; ++j) {
        const auto& c = d->contact[j];
        if (c.geom[0] < 0 || c.geom[1] < 0 || c.dist > 0 || c.exclude) continue;
        unsigned mask = 0;
        for (size_t i = 0; i < carts_.size(); ++i)
          if (m->geom_bodyid[c.geom[0]] == carts_[i] || m->geom_bodyid[c.geom[1]] == carts_[i])
            mask |= 1u << i;
        if (mask & (mask - 1))
          other |= mask;
        else
          primary |= mask;
      }
      std::fprintf(file, "%.3f,%.6f,%.6f", d->time, d->qpos[0], d->qpos[1]);
      for (int body : carts_) {
        // World-aligned slides. xpos still holds the pre-integration position.
        const auto* origin = m->body_pos + 3 * body;
        const auto* slide = d->qpos + m->jnt_qposadr[m->body_jntadr[body]];
        std::fprintf(file, ",%.6f,%.6f", origin[0] + slide[0], origin[1] + slide[1]);
      }
      const bool bad = d->warning[mjWARN_CONTACTFULL].number ||
                       d->warning[mjWARN_CNSTRFULL].number ||
                       (m->opt.disableflags & mjDSBL_CONTACT);
      if (std::fprintf(file, ",%u,%u,%d\n", primary, other, bad) < 0)
        throw std::runtime_error("Cannot write convoy trace");
      return;
    }
    auto* out = stream_.get();
    if (!out) return;
    if (poses_ && tick % 10 == 0) {
      std::fprintf(poses_.get(), "%.6f", d->time);
      for (int j = 0; j < m->nq; ++j) std::fprintf(poses_.get(), ",%.10g", d->qpos[j]);
      std::fputc('\n', poses_.get());
    }
    const bool incomplete = d->warning[mjWARN_CONTACTFULL].number ||
                            d->warning[mjWARN_CNSTRFULL].number ||
                            (m->opt.disableflags & mjDSBL_CONTACT);
    std::fprintf(out, "step\t%u\t%llu\t%d\t%d\n", round_, (unsigned long long)tick, d->ncon,
                 incomplete);
    for (int j = 0; j < d->ncon; ++j) {
      const auto& c = d->contact[j];
      std::fprintf(out,
                   "pair\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%.17g"
                   "\t%.17g\t%.17g\t%.17g\t%.17g\t%.17g\t%.17g\n",
                   c.geom[0], c.geom[1], c.flex[0], c.flex[1], c.elem[0], c.elem[1], c.vert[0],
                   c.vert[1], c.exclude, c.efc_address, c.dist, c.pos[0], c.pos[1], c.pos[2],
                   c.frame[0], c.frame[1], c.frame[2]);
    }
    if (std::ferror(out)) throw std::runtime_error("Cannot write contact evidence");
  }

 private:
  std::unique_ptr<FILE, int (*)(FILE*)> stream_{nullptr, std::fclose};
  std::unique_ptr<FILE, int (*)(FILE*)> poses_{nullptr, std::fclose};
  std::array<int, 4> carts_{};
  std::unique_ptr<FILE, int (*)(FILE*)> convoy_{nullptr, std::fclose};
  unsigned round_ = 1;
};
}  // namespace sentry
