#include "model_additions.hpp"

#include <tinyxml2.h>

#include <stdexcept>
#include <string>
namespace sentry::full {
namespace fs = std::filesystem;
namespace {
tinyxml2::XMLElement* named(tinyxml2::XMLElement* root, const std::string& name) {
  if (!root) return nullptr;
  if (root->Attribute("name") && root->Attribute("name") == name) return root;
  for (auto* c = root->FirstChildElement(); c; c = c->NextSiblingElement())
    if (auto* found = named(c, name)) return found;
  return nullptr;
}
}  // namespace
void add_rotors(const fs::path& path) {
  tinyxml2::XMLDocument xml;
  if (xml.LoadFile(path.c_str())) throw std::runtime_error("Cannot load generated scene");
  auto* root = xml.RootElement();
  auto* chassis = named(root, "chassis_turntable");
  if (!chassis) throw std::runtime_error("Missing chassis");
  for (auto name : {"rotor_left", "rotor_right", "feeder"}) {
    auto* body = xml.NewElement("body");
    body->SetAttribute("name", name);
    body->SetAttribute("pos", "0 0 0.15");
    auto* inertia = xml.NewElement("inertial");
    inertia->SetAttribute("pos", "0 0 0");
    inertia->SetAttribute("mass", ".05");
    inertia->SetAttribute("diaginertia", ".0001 .0001 .0001");
    body->InsertEndChild(inertia);
    auto* joint = xml.NewElement("joint");
    joint->SetAttribute("name", name);
    joint->SetAttribute("type", "hinge");
    joint->SetAttribute("axis", "0 0 1");
    joint->SetAttribute("limited", "false");
    joint->SetAttribute("damping", std::string(name) == "feeder" ? ".00001" : ".0001");
    body->InsertEndChild(joint);
    chassis->InsertEndChild(body);
    auto* motor = xml.NewElement("motor");
    motor->SetAttribute("name", (std::string(name) + "_torque").c_str());
    motor->SetAttribute("joint", name);
    root->FirstChildElement("actuator")->InsertEndChild(motor);
  }
  for (auto* key = root->FirstChildElement("keyframe")->FirstChildElement("key"); key;
       key = key->NextSiblingElement("key")) {
    key->SetAttribute("qpos", (std::string(key->Attribute("qpos")) + " 0 0 0").c_str());
  }
  if (xml.SaveFile(path.c_str())) throw std::runtime_error("Cannot save rotor scene");
}
}  // namespace sentry::full
