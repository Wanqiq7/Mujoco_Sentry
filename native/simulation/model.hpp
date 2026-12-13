#pragma once
#include <filesystem>
namespace sentry {
struct Terrain {
  double start = 1.5, y = 0, width = 3, gentle_length = 2, main_length = 3, platform_length = 2,
         gentle_deg = 3, main_deg = 12;
};
void build_model(const std::filesystem::path& assets, const std::filesystem::path& cad,
                 const std::filesystem::path& output, bool full_mesh = false,
                 const Terrain& terrain = {}, const std::filesystem::path& scene = {});
}  // namespace sentry
