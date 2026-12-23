#include "lidar_warp_native.hpp"

#include <warp.h>
#include <zlib.h>

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace sentry {
namespace {
void check(bool ok, const char* operation) {
  if (!ok)
    throw std::runtime_error(std::string("MID360 Warp ") + operation + ": " +
                             wp_get_error_string());
}
template <class T>
struct Device {
  void* ctx{};
  T* ptr{};
  int count{};
  void create(void* context, int n) {
    ctx = context;
    count = n;
    if (n) ptr = static_cast<T*>(wp_alloc_device(ctx, sizeof(T) * n));
    if (n && !ptr) throw std::runtime_error("MID360 device allocation failed");
  }
  void upload(std::vector<T>& values) {
    if (!values.empty() && !wp_memcpy_h2d(ctx, ptr, values.data(), values.size() * sizeof(T)))
      throw std::runtime_error("MID360 device upload failed");
  }
  wp::array_t<T> array() const { return {ptr, count}; }
  ~Device() {
    if (ptr) wp_free_device(ctx, ptr);
  }
  Device() = default;
  Device(const Device&) = delete;
  Device& operator=(const Device&) = delete;
};
struct Mesh {
  Device<wp::vec3> points;
  Device<int> faces;
  uint64_t id{};
  ~Mesh() {
    if (id) wp_mesh_destroy_device(id);
  }
};
struct Slot {
  float* poses{};
  int* cursor{};
  float* result{};
  void* done{};
  void* graph_exec{};
  uint64_t epoch{};
  uint32_t rays{};
  ~Slot() {
    if (done) wp_cuda_event_destroy(done);
    if (poses) wp_free_pinned(poses);
    if (cursor) wp_free_pinned(cursor);
    if (result) wp_free_pinned(result);
  }
};

// Device buffers and meshes must be released before their stream and context.
struct WarpRuntime {
  void* ctx{};
  void* stream{};
  void* module{};
  void* previous_stream{};
  void* update{};
  void* trace{};

  void initialize(const std::filesystem::path& cubin) {
    if (wp_init("1.20.0") != 0)
      throw std::runtime_error("MID360 Warp 1.20.0 initialization failed");
    if (!wp_is_cuda_enabled() || wp_cuda_device_get_count() < 1 || wp_cuda_device_get_arch(0) != 89)
      throw std::runtime_error("MID360 requires an sm_89 CUDA device");
    ctx = wp_cuda_device_get_primary_context(0);
    if (!ctx) throw std::runtime_error("MID360 CUDA context unavailable");
    wp_cuda_context_push_current(ctx);
    stream = wp_cuda_stream_create(ctx, 0);
    check(stream, "create stream");
    previous_stream = wp_cuda_context_get_stream(ctx);
    wp_cuda_context_set_stream(ctx, stream, 0);
    module = wp_cuda_load_module(ctx, cubin.c_str());
    check(module, "load CUBIN");
    update = wp_cuda_get_kernel(ctx, module, "update_active_aabbs_kernel_cuda_kernel_forward");
    check(update, "resolve AABB kernel");
    trace = wp_cuda_get_kernel(ctx, module, "trace_active_bvh_kernel_cuda_kernel_forward");
    check(trace, "resolve trace kernel");
    std::cerr << "MID360 GPU: Warp 1.20.0, " << wp_cuda_device_get_name(0) << " sm_"
              << wp_cuda_device_get_arch(0) << ", CUDA driver " << wp_cuda_driver_version() << ", "
              << cubin << '\n';
  }
  ~WarpRuntime() {
    if (!ctx) return;
    if (module) {
      wp_cuda_unload_module(ctx, module);
    }
    if (stream) {
      wp_cuda_context_set_stream(ctx, previous_stream, 0);
      wp_cuda_stream_destroy(ctx, stream);
    }
    wp_cuda_context_pop_current();
  }
};
}  // namespace

struct NativeLidar final : WarpScanner, private WarpRuntime {
  int site;
  std::vector<int32_t> active;
  std::vector<std::unique_ptr<Mesh>> meshes;
  Device<int32_t> types, mesh_indices, cursor_d;
  Device<uint64_t> mesh_ids;
  Device<wp::vec3> sizes, centers, extents, lowers, uppers, directions;
  Device<float> poses_d, distances;
  uint64_t bvh{};
  std::array<Slot, kMaxInFlight> slots;
  unsigned head{}, pending{};
  int n_dirs{};

  template <class T>
  void init(Device<T>& d, std::vector<T>& v) {
    d.create(ctx, v.size());
    d.upload(v);
  }
  template <class T>
  void init(Device<T>& d, int n) {
    d.create(ctx, n);
  }
  // Warp AOT takes a 1D launch descriptor followed by the kernel arguments by value.
  template <class... Args>
  void launch(void* fn, unsigned count, Args... args) {
    wp::launch_bounds_t<1> bounds{{count}, count, 1};
    void* params[]{&bounds, &args...};
    check(wp_cuda_launch_kernel(ctx, fn, count, 0, 256, 1, 1, 0, params, stream, nullptr) == 0,
          "launch kernel");
  }

  NativeLidar(const mjModel* m, int site_id, const std::filesystem::path& pattern,
              const std::filesystem::path& resources)
      : site(site_id) {
    initialize(resources / "lidar.cubin");
    load_directions(resources / "directions.bin", pattern);
    load_geometry(m);
    int n = active.size();
    init(lowers, n);
    init(uppers, n);
    init(poses_d, (n + 1) * 12);
    init(cursor_d, 1);
    init(distances, 24000);
    for (auto& slot : slots) {
      slot.poses = static_cast<float*>(wp_alloc_pinned((n + 1) * 12 * sizeof(float)));
      slot.cursor = static_cast<int*>(wp_alloc_pinned(sizeof(int)));
      slot.result = static_cast<float*>(wp_alloc_pinned(24000 * sizeof(float)));
      slot.done = wp_cuda_event_create(ctx, 2);  // Disable timing.
      check(slot.poses && slot.cursor && slot.result && slot.done, "allocate scan buffers");
    }
    std::cerr << "MID360 active geometry: " << n << '/' << m->ngeom << '\n';
  }

  void load_directions(const std::filesystem::path& table, const std::filesystem::path& pattern) {
    std::ifstream input(table, std::ios::binary | std::ios::ate);
    if (!input) throw std::runtime_error("MID360 direction table missing");
    auto bytes = input.tellg() - std::streamoff(sizeof(uint32_t));
    input.seekg(0);
    uint32_t expected{};
    input.read(reinterpret_cast<char*>(&expected), sizeof(expected));
    if (bytes < 48000 * 12 || bytes % 12)
      throw std::runtime_error("MID360 direction table invalid");
    std::vector<wp::vec3> dirs(static_cast<size_t>(bytes) / 12);
    input.read(reinterpret_cast<char*>(dirs.data()), bytes);
    // Keep the generated table paired with the runtime pattern.
    std::ifstream angles(pattern, std::ios::binary | std::ios::ate);
    if (!input || !angles) throw std::runtime_error("MID360 pattern or directions missing");
    std::vector<unsigned char> raw(angles.tellg());
    angles.seekg(0);
    angles.read(reinterpret_cast<char*>(raw.data()), raw.size());
    if (!angles || crc32(0, raw.data(), raw.size()) != expected)
      throw std::runtime_error("MID360 pattern changed. Rebuild the Warp direction table");
    n_dirs = static_cast<int>(dirs.size()) - 24000;
    init(directions, dirs);
  }

  std::unique_ptr<Mesh> make_mesh(const mjModel* m, int type, int data_id) {
    auto mesh = std::make_unique<Mesh>();
    std::vector<wp::vec3> vertices;
    std::vector<int> faces;
    if (type == mjGEOM_MESH) {
      int start = m->mesh_vertadr[data_id], n = m->mesh_vertnum[data_id];
      vertices.resize(n);
      for (int i = 0; i < n; ++i)
        for (int j = 0; j < 3; ++j) vertices[i][j] = m->mesh_vert[3 * (start + i) + j];
      int begin = m->mesh_faceadr[data_id], nf = m->mesh_facenum[data_id];
      faces.assign(m->mesh_face + 3 * begin, m->mesh_face + 3 * (begin + nf));
    } else {
      int rows = m->hfield_nrow[data_id], cols = m->hfield_ncol[data_id],
          adr = m->hfield_adr[data_id];
      auto* hs = m->hfield_size + 4 * data_id;
      vertices.resize(rows * cols);
      for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c) {
          auto& v = vertices[r * cols + c];
          v[0] = static_cast<float>(-hs[0] + (2 * hs[0] / (cols - 1)) * c);
          v[1] = static_cast<float>(-hs[1] + (2 * hs[1] / (rows - 1)) * r);
          v[2] = static_cast<float>(m->hfield_data[adr + r * cols + c] * hs[2]);
        }
      for (int r = 0; r < rows - 1; ++r)
        for (int c = 0; c < cols - 1; ++c) {
          int a = r * cols + c, b = a + 1, d = a + cols, e = d + 1;
          faces.insert(faces.end(), {a, b, e, a, e, d});
        }
    }
    init(mesh->points, vertices);
    init(mesh->faces, faces);
    mesh->id =
        wp_mesh_create_device(ctx, mesh->points.array(), {}, mesh->faces.array(), vertices.size(),
                              faces.size() / 3, 0, BVH_CONSTRUCTOR_SAH, nullptr, 1);
    if (!mesh->id) throw std::runtime_error("MID360 mesh BVH creation failed");
    return mesh;
  }

  void load_geometry(const mjModel* m) {
    std::vector<int32_t> geom_types, indices;
    std::vector<wp::vec3> geom_sizes, aabb_centers, aabb_extents;
    std::map<std::pair<int, int>, int> mesh_indices_by_id;
    const int excluded = m->site_bodyid[site];
    for (int g = 0; g < m->ngeom; ++g) {
      if (m->geom_bodyid[g] == excluded || m->geom_group[g] > 2) continue;
      active.push_back(g);
      int type = m->geom_type[g];
      geom_types.push_back(type);
      wp::vec3 size{}, center{}, extent{};
      for (int j = 0; j < 3; ++j) {
        size[j] = static_cast<float>(m->geom_size[3 * g + j]);
        center[j] = static_cast<float>(m->geom_aabb[6 * g + j]);
        extent[j] = static_cast<float>(m->geom_aabb[6 * g + 3 + j]);
      }
      if (type == mjGEOM_CAPSULE || type == mjGEOM_CYLINDER) {
        size[2] = size[1];
        size[1] = size[0];
      }
      if (type == mjGEOM_PLANE) {
        center = wp::vec3();
        extent = size;
      }
      geom_sizes.push_back(size);
      aabb_centers.push_back(center);
      aabb_extents.push_back(extent);
      int mesh_idx = -1, data_id = m->geom_dataid[g];
      if ((type == mjGEOM_HFIELD || type == mjGEOM_MESH) && data_id >= 0) {
        auto [it, inserted] = mesh_indices_by_id.try_emplace({type, data_id}, meshes.size());
        mesh_idx = it->second;
        if (inserted) {
          meshes.push_back(make_mesh(m, type, data_id));
        }
      }
      indices.push_back(mesh_idx);
    }
    init(types, geom_types);
    init(sizes, geom_sizes);
    init(centers, aabb_centers);
    init(extents, aabb_extents);
    init(mesh_indices, indices);
    std::vector<uint64_t> ids;
    for (auto& mesh : meshes) ids.push_back(mesh->id);
    init(mesh_ids, ids);
  }

  ~NativeLidar() override {
    wp_cuda_stream_synchronize(stream);
    for (auto& slot : slots)
      if (slot.graph_exec) wp_cuda_graph_exec_destroy(ctx, slot.graph_exec);
    if (bvh) {
      wp_bvh_destroy_device(bvh);
    }
  }

  void scan(unsigned rays, Slot& slot) {
    wp_cuda_context_set_stream(ctx, stream, 0);
    check(wp_memcpy_h2d(ctx, poses_d.ptr, slot.poses, poses_d.count * sizeof(float), stream),
          "upload poses");
    check(wp_memcpy_h2d(ctx, cursor_d.ptr, slot.cursor, sizeof(int), stream), "upload cursor");
    if (active.empty()) {
      std::fill_n(slot.result, rays, -1.f);
      return;
    }
    const int count = active.size();
    launch(update, count, types.array(), sizes.array(), centers.array(), extents.array(),
           poses_d.array(), lowers.array(), uppers.array());
    if (!bvh) {
      // Build the scene from the first real poses, then refit on the same stream.
      check(wp_cuda_stream_synchronize(stream), "initial AABBs");
      bvh = wp_bvh_create_device(ctx, lowers.ptr, uppers.ptr, count, BVH_CONSTRUCTOR_LBVH, nullptr,
                                 1);
      check(bvh, "build scene BVH");
    } else {
      wp_bvh_refit_device(bvh);
    }
    launch(trace, rays, count, bvh, types.array(), sizes.array(), mesh_indices.array(),
           mesh_ids.array(), poses_d.array(), directions.array(), cursor_d.array(), 40.f, .1f,
           distances.array());
    check(wp_memcpy_d2h(ctx, slot.result, distances.ptr, rays * sizeof(float), stream),
          "download ranges");
  }

  void execute(unsigned rays, Slot& slot) {
    // The first scan builds the BVH. Each slot then replays its own pinned addresses.
    if (!bvh) {
      scan(rays, slot);
    } else {
      if (slot.graph_exec && slot.rays != rays) {
        wp_cuda_graph_exec_destroy(ctx, slot.graph_exec);
        slot.graph_exec = nullptr;
      }
      if (!slot.graph_exec) {
        void* graph = nullptr;
        check(wp_cuda_graph_begin_capture(ctx, stream, 0, WP_CUDA_GRAPH_CAPTURE_MODE_THREAD_LOCAL),
              "begin capture");
        scan(rays, slot);
        check(wp_cuda_graph_end_capture(ctx, stream, &graph), "end capture");
        bool ok = wp_cuda_graph_create_exec(ctx, stream, graph, &slot.graph_exec);
        wp_cuda_graph_destroy(ctx, graph);
        check(ok, "instantiate scan graph");
      }
      check(wp_cuda_graph_launch(slot.graph_exec, stream), "launch scan graph");
    }
    slot.rays = rays;
    wp_cuda_event_record(slot.done, stream);
  }

  unsigned in_flight() const override { return pending; }

  void submit(const mjData* data, uint64_t epoch, size_t cursor, unsigned rays) override {
    if (!rays || rays > 24000 || pending == kMaxInFlight)
      throw std::runtime_error("MID360 queue full or invalid ray count");
    auto index = (head + pending) % kMaxInFlight;
    auto& slot = slots[index];
    float* poses = slot.poses;
    for (int g : active) {
      for (int i = 0; i < 3; ++i) *poses++ = static_cast<float>(data->geom_xpos[3 * g + i]);
      for (int i = 0; i < 9; ++i) *poses++ = static_cast<float>(data->geom_xmat[9 * g + i]);
    }
    for (int i = 0; i < 3; ++i) *poses++ = static_cast<float>(data->site_xpos[3 * site + i]);
    for (int i = 0; i < 9; ++i) *poses++ = static_cast<float>(data->site_xmat[9 * site + i]);
    *slot.cursor = cursor % n_dirs;
    slot.epoch = epoch;
    execute(rays, slot);
    ++pending;
  }

  bool receive(bool blocking, uint64_t& epoch, uint32_t& rays,
               std::vector<float>& ranges) override {
    if (!pending) return false;
    auto& slot = slots[head];
    if (!blocking && wp_cuda_event_query(slot.done) != 0) return false;
    check(wp_cuda_event_synchronize(slot.done), "wait scan");
    epoch = slot.epoch;
    rays = slot.rays;
    ranges.assign(slot.result, slot.result + rays);
    head = (head + 1) % kMaxInFlight;
    --pending;
    return true;
  }
};

extern "C" WarpScanner* mid360_gpu_create(const mjModel* model, int site, const char* pattern,
                                          const char* resources) {
  return new NativeLidar(model, site, pattern, resources);
}
}  // namespace sentry
