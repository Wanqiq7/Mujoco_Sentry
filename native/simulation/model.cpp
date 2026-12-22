#include "model.hpp"
#include "../full/model_additions.hpp"

#include <mujoco/mujoco.h>
#include <tinyxml2.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "omni_contact.hpp"
#include "convoy.hpp"
#include "simulation_time.hpp"
namespace sentry {
namespace {
namespace fs = std::filesystem;
using tinyxml2::XMLElement;
XMLElement* required(XMLElement* parent, const char* name) {
  auto* child = parent ? parent->FirstChildElement(name) : nullptr;
  if (!child) throw std::runtime_error(std::string("Missing XML element: ") + name);
  return child;
}
std::string attr(XMLElement* element, const char* name) {
  const char* value = element ? element->Attribute(name) : nullptr;
  if (!value) throw std::runtime_error(std::string("Missing XML attribute: ") + name);
  return value;
}
XMLElement* named(XMLElement* root, const char* type, const std::string& name) {
  if (!root) return nullptr;
  if (std::string(root->Name()) == type && root->Attribute("name") &&
      name == root->Attribute("name"))
    return root;
  for (auto* el = root->FirstChildElement(); el; el = el->NextSiblingElement())
    if (auto* found = named(el, type, name)) return found;
  return nullptr;
}
void load(tinyxml2::XMLDocument& doc, const fs::path& file) {
  if (doc.LoadFile(file.c_str()) != tinyxml2::XML_SUCCESS)
    throw std::runtime_error("Cannot load " + file.string() + ": " + doc.ErrorStr());
}
// MuJoCo's STL decoder caps each mesh at 200k triangles. OBJ supports the
// complete CAD visual surface. Convert only oversized binary STLs, without
// decimation or changing vertices, so --full-mesh preserves all triangles.
fs::path compatible_mesh(const fs::path& source, const fs::path& output) {
  if (source.extension() != ".stl") return source;
  std::ifstream input(source, std::ios::binary);
  input.seekg(80);
  uint32_t triangles = 0;
  input.read(reinterpret_cast<char*>(&triangles), 4);
  if (!input || triangles <= 200000) return source;
  if (fs::file_size(source) != 84ULL + 50ULL * triangles)
    throw std::runtime_error("Invalid binary STL: " + source.string());
  fs::create_directories(fs::absolute(output).parent_path());
  auto converted = fs::absolute(output).parent_path() / (source.stem().string() + ".obj");
  std::ofstream obj(converted);
  obj << std::setprecision(9);
  for (uint32_t i = 0; i < triangles; ++i) {
    float data[12];
    uint16_t attribute;
    input.read(reinterpret_cast<char*>(data), sizeof(data));
    input.read(reinterpret_cast<char*>(&attribute), 2);
    for (int v = 0; v < 3; ++v)
      obj << "v " << data[3 + 3 * v] << ' ' << data[4 + 3 * v] << ' ' << data[5 + 3 * v] << '\n';
    obj << "f " << 3ULL * i + 1 << ' ' << 3ULL * i + 2 << ' ' << 3ULL * i + 3 << '\n';
  }
  if (!input || !obj)
    throw std::runtime_error("Failed to convert full CAD mesh: " + source.string());
  return converted;
}
void add_convoy(tinyxml2::XMLDocument& scene, XMLElement* custom, const fs::path& dir,
                int start) {
  tinyxml2::XMLDocument source;
  load(source, dir / "convoy.xml");
  auto* root = source.RootElement();
  auto* model = scene.RootElement();
  auto* key = required(required(model, "keyframe"), "key");
  auto* initial = scene.NewElement("numeric");
  initial->SetAttribute("name", "convoy_start");
  initial->SetAttribute("data", start);
  custom->InsertEndChild(initial);
  constexpr std::array colors{".94 .10 .12 1", ".12 .31 .98 1", ".02 .85 .95 1", "1 .46 .06 1"};
  for (size_t i = 0; i < cart_names.size(); ++i) {
    const std::string name = cart_names[i];
    auto* route = named(root, "numeric", name);
    if (!route) throw std::runtime_error("Missing patrol " + name);
    custom->InsertEndChild(route->DeepClone(&scene));
    std::istringstream data(attr(route, "data"));
    double stage, speed, x, y, sx = 0, sy = 0;
    int count = 0;
    double previous = 0;
    while (data >> stage) {
      if (!(data >> speed >> x >> y) || stage < previous || stage > 8 ||
          std::floor(stage) != stage || (count == 0 ? stage != 0 : speed <= 0))
        throw std::runtime_error("Invalid patrol " + name);
      previous = stage;
      if (!count || (name != "orange" && stage < start)) {
        sx = x;
        sy = y;
      }
      ++count;
    }
    if (!data.eof() || count < 2) throw std::runtime_error("Incomplete patrol " + name);
    auto* body = required(required(root, "worldbody"), "body")->DeepClone(&scene)->ToElement();
    body->SetAttribute("name", (name + "_cart").c_str());
    std::ostringstream pos;
    pos << std::setprecision(16) << sx << ' ' << sy << ' ' << lane_height(sy);
    body->SetAttribute("pos", pos.str().c_str());
    for (auto* geom = body->FirstChildElement("geom"); geom; geom = geom->NextSiblingElement("geom")) {
      geom->SetAttribute("name", (name + "_" + attr(geom, "name")).c_str());
      geom->SetAttribute("contype", 4);
      geom->SetAttribute("conaffinity", 5);
      geom->SetAttribute("group", 2);
      if (!geom->Attribute("rgba")) geom->SetAttribute("rgba", colors[i]);
    }
    for (auto* j = body->FirstChildElement("joint"); j; j = j->NextSiblingElement("joint")) {
      const auto axis = name + "_" + attr(j, "name");
      j->SetAttribute("name", axis.c_str());
      auto* drive = required(required(root, "actuator"), "position")->DeepClone(&scene)->ToElement();
      drive->SetAttribute("name", axis.c_str());
      drive->SetAttribute("joint", axis.c_str());
      required(model, "actuator")->InsertEndChild(drive);
    }
    required(model, "worldbody")->InsertEndChild(body);
    key->SetAttribute("qpos", (attr(key, "qpos") + " 0 0 0").c_str());
  }
}
}  // namespace
void build_model(const fs::path& assets, const fs::path& cad, const fs::path& output,
                 bool full_mesh, const Terrain& terrain, const fs::path& world_file) {
  tinyxml2::XMLDocument scene, urdf;
  load(scene, assets / "scene-template.xml");
  load(urdf, cad / "360_asm.urdf");
  auto* root = required(&*scene.RootElement(), "asset");
  auto* robot = urdf.RootElement();
  for (auto* link = robot->FirstChildElement("link"); link;
       link = link->NextSiblingElement("link")) {
    const auto name = attr(link, "name");
    auto* body = named(scene.RootElement(), "body", name);
    auto* inertial = link->FirstChildElement("inertial");
    if (body && inertial) {
      auto* target = required(body, "inertial");
      auto* origin = inertial->FirstChildElement("origin");
      target->SetAttribute("pos",
                           origin && origin->Attribute("xyz") ? origin->Attribute("xyz") : "0 0 0");
      target->SetAttribute("mass", attr(required(inertial, "mass"), "value").c_str());
      auto* tensor = required(inertial, "inertia");
      std::ostringstream values;
      for (const auto* field : {"ixx", "iyy", "izz", "ixy", "ixz", "iyz"})
        values << attr(tensor, field) << ' ';
      target->SetAttribute("fullinertia", values.str().c_str());
      // This CAD's inertial frames are aligned. Reject unsupported rotations
      // explicitly rather than silently interpreting the tensor in another frame.
      if (origin && origin->Attribute("rpy")) {
        std::istringstream angles(origin->Attribute("rpy"));
        double r = 0, p = 0, y = 0;
        angles >> r >> p >> y;
        if (r != 0 || p != 0 || y != 0)
          throw std::runtime_error("Rotated CAD inertial frame requires tensor rotation: " + name);
      }
    }
    auto* visual = link->FirstChildElement("visual");
    if (!visual) continue;
    auto* geometry = visual->FirstChildElement("geometry");
    auto* mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr;
    if (!mesh) continue;
    auto* target = named(root, "mesh", "mesh_" + name);
    if (!target) throw std::runtime_error("Unsupported visual CAD link: " + name);
    fs::path file = cad / attr(mesh, "filename");
    const auto simplified = cad / "meshes" / "folding" / file.filename();
    if (!full_mesh && fs::exists(simplified)) file = simplified;
    if (!fs::exists(file)) throw std::runtime_error("Missing mesh: " + file.string());
    file = compatible_mesh(file, output);
    target->SetAttribute("file",
                         fs::relative(fs::absolute(file), fs::absolute(output).parent_path())
                             .generic_string()
                             .c_str());
  }
  for (auto* joint = robot->FirstChildElement("joint"); joint;
       joint = joint->NextSiblingElement("joint")) {
    const auto name = attr(joint, "name");
    auto* target = named(scene.RootElement(), "joint", name);
    if (!target) {
      // MID360 is fixed; the massless yaw intermediate is collapsed into yaw_base.
      if (name == "yaw_joint6")
        target = named(scene.RootElement(), "body", "MID360");
      else
        continue;
    }
    auto* body = std::string(target->Name()) == "body" ? target : target->Parent()->ToElement();
    if (auto* origin = joint->FirstChildElement("origin")) {
      if (origin->Attribute("xyz")) body->SetAttribute("pos", origin->Attribute("xyz"));
      if (origin->Attribute("rpy")) {
        std::istringstream angles(origin->Attribute("rpy"));
        double r = 0, p = 0, y = 0;
        angles >> r >> p >> y;
        if (r != 0 || p != 0 || y != 0)
          throw std::runtime_error("Unsupported nonzero CAD joint origin rotation: " + name);
      }
    }
    if (auto* axis = joint->FirstChildElement("axis");
        axis && std::string(target->Name()) == "joint")
      target->SetAttribute("axis", attr(axis, "xyz").c_str());
    if (name == "yaw_joint2" || name == "yaw_joint4" || name == "yaw_joint5") {
      target->SetAttribute("solreflimit", "0.001 1");
      target->SetAttribute("solimplimit", "0.99 0.999 0.001");
    }
  }
  scene.RootElement()->FirstChildElement("option")->SetAttribute("timestep", kSimulationPeriodSeconds);
  auto* custom = scene.RootElement()->FirstChildElement("custom");
  if (!custom) {
    custom = scene.NewElement("custom");
    scene.RootElement()->InsertEndChild(custom);
  }
  auto* numeric = scene.NewElement("numeric");
  numeric->SetAttribute("name", "sentry_terrain");
  std::ostringstream metadata;
  metadata << std::setprecision(17) << terrain.start << ' ' << terrain.y << ' ' << terrain.width
           << ' ' << terrain.gentle_length << ' ' << terrain.main_length << ' '
           << terrain.platform_length << ' ' << terrain.gentle_deg << ' ' << terrain.main_deg;
  numeric->SetAttribute("data", metadata.str().c_str());
  custom->InsertEndChild(numeric);
  if (!world_file.empty()) {
    tinyxml2::XMLDocument world;
    load(world, world_file);
    auto* worldbody = required(scene.RootElement(), "worldbody");
    if (auto* world_assets = world.RootElement()->FirstChildElement("asset")) {
      for (auto* element = world_assets->FirstChildElement(); element;
           element = element->NextSiblingElement()) {
        if (std::string(element->Name()) != "mesh")
          throw std::runtime_error("Scene assets currently accept meshes only");
        auto* copy = element->DeepClone(&scene)->ToElement();
        auto source = fs::absolute(world_file).parent_path() / attr(element, "file");
        copy->SetAttribute("file",
                           fs::relative(source, fs::absolute(output).parent_path()).c_str());
        root->InsertEndChild(copy);
      }
    }
    const bool replace_ground = named(world.RootElement(), "numeric", "sentry_replace_ground");
    if (replace_ground) {
      for (const auto* name : {"floor", "ramp_gentle", "ramp_main", "ramp_platform"})
        worldbody->DeleteChild(named(worldbody, "geom", name));
    }
    auto* objects = required(world.RootElement(), "worldbody");
    for (auto* element = objects->FirstChildElement(); element;
         element = element->NextSiblingElement()) {
      const std::string kind = element->Name();
      if (kind != "geom" && kind != "flexcomp")
        throw std::runtime_error("Scene worldbody currently accepts static geoms only");
      auto* copy = element->DeepClone(&scene)->ToElement();
      if (kind == "geom") {
        copy->SetAttribute("group", 2);
        const bool mesh = element->Attribute("mesh");
        copy->SetAttribute("contype", mesh ? 0 : 2);
        copy->SetAttribute("conaffinity", mesh ? 0 : 1);
      } else if (element->Attribute("file")) {
        auto* size = required(scene.RootElement(), "size");
        size->DeleteAttribute("njmax");
        size->DeleteAttribute("nconmax");
        size->SetAttribute("memory", "256M");
        auto source = fs::absolute(world_file).parent_path() / attr(element, "file");
        copy->SetAttribute("file",
                           fs::relative(source, fs::absolute(output).parent_path()).c_str());
      }
      worldbody->InsertEndChild(copy);
    }
  }
  {
    auto* worldbody = required(scene.RootElement(), "worldbody");
    for (const auto* name : {"floor", "ramp_gentle", "ramp_main", "ramp_platform"}) {
      if (auto* geom = named(worldbody, "geom", name)) {
        geom->SetAttribute("group", 2);
        geom->SetAttribute("contype", 2);
        geom->SetAttribute("conaffinity", 1);
      }
    }
    // Mesh scenes need finite wheel contact on edges and concurrent surfaces.
    // Keep CAD render meshes separate from the smooth roller envelope.
    auto* option = required(scene.RootElement(), "option");
    option->SetAttribute("integrator", "implicitfast");
    option->SetAttribute("cone", "elliptic");
    for (int wheel = 0; wheel < 4; ++wheel) {
      const char* names[] = {"RF_Wheel", "LF_Wheel", "LB_Wheel", "RB_Wheel"};
      auto* body = named(worldbody, "body", names[wheel]);
      const auto axis = attr(named(body, "joint", "360_joint" + std::to_string(wheel + 1)), "axis");
      std::istringstream axis_values(axis);
      std::ostringstream position, size;
      double component;
      while (axis_values >> component) position << component * kRollerEnvelopeOffset << ' ';
      size << std::setprecision(17) << kWheelRadius << ' ' << kWheelRadius << ' '
           << kRollerEnvelopeHalfWidth;
      auto* collision = scene.NewElement("geom");
      collision->SetAttribute("name", (std::string(names[wheel]) + "_contact").c_str());
      collision->SetAttribute("type", "ellipsoid");
      collision->SetAttribute("size", size.str().c_str());
      collision->SetAttribute("pos", position.str().c_str());
      collision->SetAttribute("zaxis", axis.c_str());
      collision->SetAttribute("group", 3);
      collision->SetAttribute("contype", 1);
      collision->SetAttribute("conaffinity", 2);
      collision->SetAttribute("condim", 3);
      // Let the compliant roller, not an average with the rigid terrain,
      // determine the normal response. Stiffen progressively under load.
      collision->SetAttribute("priority", 1);
      collision->SetAttribute("solref", "0.025 1");
      collision->SetAttribute("solimp", "0.70 0.95 0.004");
      body->InsertEndChild(collision);
    }

    // CAD mechanism surfaces still collide independently of the wheels.
    for (const auto* name : {"360_base", "yaw_base", "yaw_link1", "big_pitch", "yaw_link3",
                             "yaw_link4", "small_pitch"}) {
      auto* body = named(worldbody, "body", name);
      auto* visual = body ? body->FirstChildElement("geom") : nullptr;
      if (!visual) continue;
      auto* collision = visual->DeepClone(&scene)->ToElement();
      collision->SetAttribute("name", (std::string(name) + "_world_collision").c_str());
      collision->SetAttribute("group", 3);
      collision->SetAttribute("contype", 1);
      collision->SetAttribute("conaffinity", 2);
      body->InsertEndChild(collision);
    }
    // Use an oriented box aligned with the 37 deg tilted MID360 housing rather than
    // a single convex hull over the high-triangle visual mesh.
    if (auto* body = named(worldbody, "body", "MID360")) {
      auto* collision = scene.NewElement("geom");
      collision->SetAttribute("name", "MID360_world_collision");
      collision->SetAttribute("type", "box");
      collision->SetAttribute("size", "0.0329 0.0367 0.0303");
      collision->SetAttribute("pos", "-0.00571 0.00342 -0.00758");
      collision->SetAttribute("euler", "0 0.6457718232379019 0");
      collision->SetAttribute("group", 3);
      collision->SetAttribute("contype", 1);
      collision->SetAttribute("conaffinity", 2);
      body->InsertEndChild(collision);
    }
    auto* contact = scene.RootElement()->FirstChildElement("contact");
    if (!contact) {
      contact = scene.NewElement("contact");
      scene.RootElement()->InsertEndChild(contact);
    }
    const auto pair = [&](const char* first, const char* second) {
      auto* element = scene.NewElement("pair");
      element->SetAttribute("geom1", first);
      element->SetAttribute("geom2", second);
      contact->InsertEndChild(element);
      return element;
    };
    pair("small_pitch_world_collision", "MID360_world_collision");

    const auto contact_geom = [&](const char* body_name, const char* name, const char* type) {
      auto* geom = scene.NewElement("geom");
      geom->SetAttribute("name", name);
      geom->SetAttribute("type", type);
      geom->SetAttribute("group", 3);
      geom->SetAttribute("contype", 0);
      geom->SetAttribute("conaffinity", 0);
      named(worldbody, "body", body_name)->InsertEndChild(geom);
      return geom;
    };

    // CAD patches on the chassis front crossmember and yaw base front plate.
    // The explicit pairs preserve the open space between these surfaces.
    const auto patch = [&](const char* body_name, const char* name, const char* pos,
                           const char* size) {
      auto* box = contact_geom(body_name, name, "box");
      box->SetAttribute("pos", pos);
      box->SetAttribute("size", size);
    };
    patch("360_base", "chassis_front_crossmember", ".186 0 .117", ".013 .046 .0025");
    patch("yaw_base", "yaw_base_front_plate", ".135 .010 .044", ".010 .015 .003");
    pair("small_pitch_world_collision", "chassis_front_crossmember");
    pair("yaw_link4_world_collision", "chassis_front_crossmember");
    pair("small_pitch_world_collision", "yaw_base_front_plate");

    // Vertices clipped along chassis CAD triangle edges, in 360_base local meters.
    // The separate crossmember end and corner facets preserve the intervening gap.
    const auto link4_patch = [&](const char* name, const char* vertices) {
      auto* mesh = scene.NewElement("mesh");
      mesh->SetAttribute("name", name);
      mesh->SetAttribute("vertex", vertices);
      root->InsertEndChild(mesh);
      contact_geom("360_base", name, "mesh")->SetAttribute("mesh", name);
      auto* surface = pair("yaw_link4_world_collision", name);
      // Allow for the contact solver's finite compression.
      surface->SetAttribute("margin", "0.0008");
      surface->SetAttribute("condim", 1);
      surface->SetAttribute("solref", "0.006 1");
      surface->SetAttribute("solimp", "0.90 0.98 0.001");
    };
    link4_patch("chassis_front_crossmember_end",
                "0.1717776 -0.0477005 0.1200303  0.1842384 -0.0596677 0.1195107 "
                "0.1839568 -0.0565995 0.1188778  0.1713201 -0.0485549 0.1159208");
    link4_patch("chassis_front_corner_chamfer",
                "0.1715533 -0.1008350 0.1214840  0.1754371 -0.0976581 0.1173122 "
                "0.1730067 -0.1046803 0.1193447  0.1724380 -0.1001651 0.1161770");
    link4_patch("chassis_front_corner_side",
                "0.1715533 -0.1008350 0.1214840  0.1688610 -0.1045677 0.1187711 "
                "0.1725917 -0.1036238 0.1242185  0.1724380 -0.1001651 0.1161770");
  }
  // Optional RMUC traffic adds a lidar-visible obstacle, never a second navigation stack.
  if (const char* traffic = std::getenv("SENTRY_RMUC_TRAFFIC")) {
    const std::string mode(traffic);
    if (world_file.filename() != "rmuc_2026.xml")
      throw std::runtime_error("Traffic requires RMUC 2026");
    if (mode == "convoy" || mode == "convoy-ne" || mode == "convoy-nw") {
      add_convoy(scene, custom, world_file.parent_path(),
                 mode == "convoy-ne"   ? 5
                 : mode == "convoy-nw" ? 7
                                       : 1);
    } else {
      if (mode != "moving" && mode != "park" && mode != "oncoming")
        throw std::runtime_error("Expected RMUC 2026 with moving, park or oncoming traffic");
      tinyxml2::XMLDocument cart;
      load(cart, world_file.parent_path() / "traffic.xml");
      for (auto section : {"worldbody", "actuator"}) {
        auto* part = required(cart.RootElement(), section)->FirstChildElement();
        auto* clone = part->DeepClone(&scene)->ToElement();
        if (mode == "oncoming" && clone->Attribute("name", "red_cart")) {
          clone->SetAttribute("pos", "8.95 5.45 .050");
          required(clone, "joint")->SetAttribute("axis", "-1 0 0");
        }
        required(scene.RootElement(), section)->InsertEndChild(clone);
      }
      auto* key = required(required(scene.RootElement(), "keyframe"), "key");
      key->SetAttribute("qpos", (attr(key, "qpos") + " 0").c_str());
      // Start time, travel duration and distance. Seal with the startup model for reset.
      auto* schedule = scene.NewElement("numeric");
      schedule->SetAttribute("name", "red_motion");
      schedule->SetAttribute("data", mode == "oncoming" ? "11.25 4.5 3.95"
                                     : mode == "moving" ? "11.8 12 1.8"
                                                        : "11.8 1.2 .9");
      custom->InsertEndChild(schedule);
    }
  }
  double start = terrain.start, height = 0;
  const std::array<const char*, 3> sections = {"gentle", "main", "platform"};
  const std::array<double, 3> lengths = {terrain.gentle_length, terrain.main_length,
                                         terrain.platform_length};
  const std::array<double, 3> slopes = {std::tan(terrain.gentle_deg * M_PI / 180),
                                        std::tan(terrain.main_deg * M_PI / 180), 0};
  for (int i = 0; i < 3; ++i) {
    double end = start + lengths[i], top = height + lengths[i] * slopes[i];
    std::ostringstream vertices;
    vertices << std::setprecision(17);
    for (double y : {terrain.y - terrain.width / 2, terrain.y + terrain.width / 2}) {
      vertices << start << ' ' << y << " -0.035 " << start << ' ' << y << ' ' << height << ' ';
      vertices << end << ' ' << y << " -0.035 " << end << ' ' << y << ' ' << top << ' ';
    }
    const std::string name = std::string("ramp_") + sections[i];
    named(root, "mesh", name)->SetAttribute("vertex", vertices.str().c_str());
    std::ostringstream label;
    label << (start + end) / 2 << ' ' << terrain.y + terrain.width / 2 << ' '
          << (height + top) / 2 + .03;
    named(scene.RootElement(), "site", name + "_label")->SetAttribute("pos", label.str().c_str());
    start = end;
    height = top;
  }
  if (!output.parent_path().empty()) fs::create_directories(output.parent_path());
  if (scene.SaveFile(output.c_str()) != tinyxml2::XML_SUCCESS)
    throw std::runtime_error("Cannot write model: " + output.string());
  full::add_rotors(output);
}
}  // namespace sentry
