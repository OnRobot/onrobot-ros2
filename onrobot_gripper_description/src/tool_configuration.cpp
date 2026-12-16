#include "onrobot_gripper_description/tool_configuration.hpp"

#include <yaml-cpp/yaml.h>
#include <openssl/sha.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <regex>
#include <set>
#include <sstream>
#include <vector>

namespace onrobot_gripper_description {
namespace {
namespace fs = std::filesystem;
[[noreturn]] void fail(const std::string &message) { throw ProfileError(message); }
void boundedTree(const YAML::Node &n, unsigned depth, unsigned &nodes) {
  if (depth > 32 || ++nodes > 10000) fail("configuration nesting/alias expansion exceeds limits");
  if (n.IsMap()) for (auto item : n) {
    boundedTree(item.first, depth + 1, nodes);
    boundedTree(item.second, depth + 1, nodes);
  }
  if (n.IsSequence()) for (auto item : n) boundedTree(item, depth + 1, nodes);
}
void validateStl(const std::string &bytes) {
  if (bytes.size() >= 84) {
    const auto *p = reinterpret_cast<const unsigned char *>(bytes.data() + 80);
    const uint32_t count = uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
      (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
    if (count && bytes.size() == 84ULL + 50ULL * count) {
      for (uint32_t face = 0; face < count; ++face) for (int k = 0; k < 12; ++k) {
        float v; std::memcpy(&v, bytes.data() + 84 + 50ULL * face + k * 4, 4);
        if (!std::isfinite(v)) fail("STL contains nonfinite coordinates");
      }
      return;
    }
  }
  // Restrict this first resource path to binary STL. It is self-contained and
  // has no hidden material/texture dependencies to omit from the identity.
  fail("mesh must be a nonempty binary STL");
}
void validateDae(const std::string &bytes) {
  if (bytes.find("<COLLADA") == std::string::npos ||
      bytes.find("<image") != std::string::npos ||
      bytes.find("<!ENTITY") != std::string::npos)
    fail("resource DAE must be self-contained geometry without image dependencies");
  // Scan tags, not the potentially many megabytes of numeric vertex arrays.
  // Running a backtracking regex over the entire document makes resolution
  // needlessly dependent on mesh tessellation and optimization build flags.
  static const std::regex external(R"(\b(url|source|target)\s*=\s*["'][^#"'])");
  for (size_t begin = bytes.find('<'); begin != std::string::npos;
       begin = bytes.find('<', begin + 1)) {
    const auto end = bytes.find('>', begin);
    if (end == std::string::npos || end - begin > 65536)
      fail("invalid or oversized DAE tag");
    if (std::regex_search(bytes.begin() + begin, bytes.begin() + end, external))
      fail("resource DAE must be self-contained geometry without image dependencies");
    begin = end;
  }
}
void fields(const YAML::Node &n, const std::string &where,
            std::initializer_list<const char *> keys) {
  if (!n.IsMap()) fail(where + " must be a map");
  std::set<std::string> allowed(keys.begin(), keys.end()), seen;
  for (const auto &entry : n) {
    if (!entry.first.IsScalar()) fail(where + " has a non-scalar key");
    const auto key = entry.first.as<std::string>();
    if (!seen.insert(key).second) fail(where + ": duplicate field " + key);
    if (!allowed.count(key)) fail(where + ": unknown field " + key);
  }
}
std::string string(const YAML::Node &n, const char *key) {
  if (!n[key] || !n[key].IsScalar()) fail(std::string("missing scalar ") + key);
  auto s = n[key].as<std::string>();
  if (s.empty()) fail(std::string(key) + " cannot be empty");
  return s;
}
double number(const YAML::Node &n) {
  if (!n.IsScalar()) fail("expected a finite number");
  const double d = n.as<double>();
  if (!std::isfinite(d)) fail("numbers must be finite");
  return d == 0.0 ? 0.0 : d;
}
std::string read(const fs::path &path) {
  if (!fs::is_regular_file(path)) fail("missing local file: " + path.string());
  // Configuration/resource consumption is bounded and never fetches URLs.
  if (fs::file_size(path) > 128 * 1024 * 1024) fail("resource exceeds 128 MiB");
  std::ifstream in(path, std::ios::binary);
  if (!in) fail("cannot read " + path.string());
  std::ostringstream out;
  out << in.rdbuf();
  if (in.bad()) fail("failed to read " + path.string());
  return out.str();
}
std::string digest(const std::string &s) {
  unsigned char bytes[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(s.data()), s.size(), bytes);
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (auto c : bytes) out << std::setw(2) << unsigned(c);
  return out.str();
}
std::string canonical(const YAML::Node &n) {
  // Every numerical field is normalized before this operation. Length framing
  // avoids delimiter ambiguity; map ordering and source paths are irrelevant.
  if (!n || n.IsNull()) return "null";
  if (n.IsMap()) {
    std::map<std::string, std::string> entries;
    for (auto e : n) entries.emplace(e.first.as<std::string>(), canonical(e.second));
    std::string s = "map{";
    for (const auto &e : entries)
      s += std::to_string(e.first.size()) + ":" + e.first + e.second;
    return s + "}";
  }
  if (n.IsSequence()) {
    std::string s = "seq[";
    for (auto e : n) s += canonical(e);
    return s + "]";
  }
  const auto s = n.as<std::string>();
  return std::to_string(s.size()) + ":" + s;
}
void vector3(YAML::Node n, const char *key, bool positive = false) {
  if (!n[key].IsSequence() || n[key].size() != 3) fail(std::string(key) + " requires three values");
  for (int i = 0; i != 3; ++i) {
    const double v = number(n[key][i]);
    if (positive && v <= 0) fail(std::string(key) + " must be positive");
    n[key][i] = v;
  }
}
std::string orientation(std::string value) {
  if (value == "inwards") value = "inward";
  if (value == "outwards") value = "outward";
  if (value != "inward" && value != "outward") fail("mounting must be inward or outward");
  return value;
}
void normalizeSettings(YAML::Node settings, const std::string &model) {
  const bool two = model.rfind("2fg", 0) == 0;
  if (two) fields(settings, "device_settings", {"finger_length_m", "finger_height_m", "fingertip_offset_m"});
  else fields(settings, "device_settings", {"fingertip_offset_m"});
  if (settings.size() == 0) fail("device_settings cannot be empty");
  for (auto entry : settings) {
    const auto key = entry.first.as<std::string>();
    const double v = number(entry.second);
    const double quantum = two && key == "fingertip_offset_m" ? .00001 : .0001;
    const double maximum = two ? (key == "fingertip_offset_m" ? .65535 : 6.5535) : 3.2767;
    if (v < (two ? 0.0 : -3.2768) || v > maximum ||
        std::abs(v / quantum - std::round(v / quantum)) > 1e-7)
      fail(key + " is outside the supported range or resolution");
    settings[key] = v;
  }
}
}  // namespace

ToolConfiguration ToolConfiguration::parse(const std::string &text,
    const std::string &directory, bool standard) {
  try {
    auto n = YAML::Load(text);
    unsigned nodes = 0; boundedTree(n, 0, nodes);
    fields(n, "configuration", {"schema_version", "kind", "name", "revision", "model",
      "mounting", "fingertip", "extension", "base_preset", "device_settings", "planning_profile",
      "attachments", "contact_material", "resources", "internal_contact_offsets"});
    if (n["schema_version"].as<int>() != 1) fail("unsupported tool-configuration schema_version");
    if (string(n, "kind") != (standard ? "standard" : "custom"))
      fail("customer files must declare kind: custom; export a preset first");
    string(n, "name");
    if (n["revision"].as<int>() < 1) fail("revision must be positive");
    n["revision"] = n["revision"].as<int>();
    n["schema_version"] = 1;
    ToolConfiguration out;
    out.model_ = string(n, "model");
    if (out.model_ != "2fg7" && out.model_ != "2fg14" && out.model_ != "rg2" && out.model_ != "rg6")
      fail("unsupported model");
    n["mounting"] = orientation(string(n, "mounting"));
    out.mounting_ = string(n, "mounting") == "inward" ? FingerMounting::Inward : FingerMounting::Outward;
    const bool two = out.model_.rfind("2fg", 0) == 0;
    const bool aluminum = n["fingertip"] && string(n, "fingertip") == "standard_aluminum";
    const bool rg_x = !two && n["fingertip"] && string(n, "fingertip") == "x_rubber";
    const std::string extension = n["extension"] ? string(n, "extension") : "none";
    if (extension != "none" && extension != "50mm" && extension != "100mm")
      fail("extension must be none, 50mm or 100mm; custom lengths belong in attachments");
    const bool extended = extension != "none";
    if (!extended) n.remove("extension");
    if (extended && (two || !n["fingertip"])) fail("catalog extensions require RG fingertips");
    if (n["fingertip"] && string(n, "fingertip") != (two ? "standard_silicone" : "standard_rubber") &&
        !(aluminum && out.model_ == "2fg7") && !rg_x) fail("unsupported standard fingertip");
    if ((rg_x || extended) && out.mounting_ != FingerMounting::Inward)
      fail("RG accessory presets currently support inward mounting only");
    if (n["base_preset"]) string(n, "base_preset");
    if (n["device_settings"]) {
      auto settings = n["device_settings"];
      normalizeSettings(settings, out.model_);
      if (settings["finger_length_m"]) out.settings_.finger_length_m = number(settings["finger_length_m"]);
      if (settings["finger_height_m"]) out.settings_.finger_height_m = number(settings["finger_height_m"]);
      if (settings["fingertip_offset_m"]) out.settings_.fingertip_offset_m = number(settings["fingertip_offset_m"]);
    }
    if (n["planning_profile"]) {
      if (n["planning_profile"].IsScalar()) {
        const auto p = string(n, "planning_profile");
        if (p.find("://") != std::string::npos) fail("planning profile must be a local file");
        out.profile_ = GripperProfile::load((fs::path(directory) / p).string());
      } else {
        out.profile_ = GripperProfile::loadText(YAML::Dump(n["planning_profile"]));
      }
      if (out.profile_->model() != out.model_) fail("planning profile model mismatch");
      const auto &map = out.profile_->map();
      if (two) {
        const double stroke = out.model_ == "2fg7" ? .019 : .025;
        if (std::abs(map.m0() - .001) > 1e-12 || map.jointDomain().minimum != 0 ||
            std::abs(map.jointDomain().maximum - stroke) > 1e-12)
          fail("custom fingers cannot redefine the model mechanism");
      } else {
        const bool rg6 = out.model_ == "rg6";
        const double phase = rg6 ? -.052524147149517135 : -.04547021241699715;
        if (std::abs(map.length() - (rg6 ? .08 : .055)) > 1e-12 ||
            std::abs(map.thickness() - (rg6 ? .0063 : .005)) > 1e-12 ||
            std::abs(map.compensation() - (rg6 ? .0105 : .0075)) > 1e-12 ||
            map.scale() != 1.0 || std::abs(map.thetaReference() - phase) > 1e-12 ||
            map.jointDomain().minimum != 0.0 ||
            std::abs(map.jointDomain().maximum -
              (rg6 ? 1.2978487644385668 : 1.3136012652574625)) > 1e-12)
          fail("custom fingers cannot redefine the model mechanism");
      }
      n["planning_profile"] = YAML::Load(out.profile_->resolvedYaml());
      if (!two && n["fingertip"]) {
        const double offset = extended ? (rg_x ? (out.model_ == "rg2" ? .0066 : .0071)
                                                  : (out.model_ == "rg2" ? .00645 : .0075))
                                      : (rg_x ? .0046 : (out.model_ == "rg2" ? .00445 : .005));
        if (std::abs(map.leftOffset() - offset) > 1e-12 ||
            std::abs(map.rightOffset() - offset) > 1e-12)
          fail("RG fingertip geometry contradicts contact offsets; provide custom attachments");
      }
      if (n["fingertip"] && two) {
        const bool inward = string(n, "mounting") == "inward";
        const double offset = out.model_ == "2fg7"
          ? (inward ? (aluminum ? 0.0 : -.001) : (aluminum ? .017 : .016))
          : (inward ? .00199 : .027);
        if (std::abs(map.leftOffset() - offset) > 1e-12 ||
            std::abs(map.rightOffset() - offset) > 1e-12)
          fail("standard fingertip geometry contradicts contact offsets; provide custom attachments");
        if (n["device_settings"] && out.model_ == "2fg7") {
          const std::map<std::string, double> stock{{"finger_length_m", .0085},
            {"finger_height_m", .045}, {"fingertip_offset_m", aluminum ? .0025 : .0035}};
          for (const auto &item : stock) {
            if (!n["device_settings"][item.first] ||
                std::abs(number(n["device_settings"][item.first]) - item.second) > 1e-12)
              fail("standard fingertip settings contradict geometry; provide custom attachments");
          }
        }
      }
      if (two && n["device_settings"]) {
        const auto settings = n["device_settings"];
        if (!settings["finger_length_m"] || !settings["fingertip_offset_m"])
          fail("2FG mapped settings require finger_length_m and fingertip_offset_m");
        const auto &map = out.profile_->map();
        const double base = out.model_ == "2fg7" ? .011 : .01815;
        const double direction = string(n, "mounting") == "inward" ? -1.0 : 1.0;
        const double span_offset = 2.0 * (base + direction * number(settings["finger_length_m"]) -
          number(settings["fingertip_offset_m"]));
        if (std::abs(map.leftOffset() + map.rightOffset() - span_offset) > 1e-10)
          fail("contact span contradicts requested device settings");
      }
      if (!two && out.settings_.fingertip_offset_m &&
          std::abs(map.leftOffset() + map.rightOffset() -
                   2.0 * *out.settings_.fingertip_offset_m) > 1e-10)
        fail("RG contact span contradicts requested fingertip offset");
    }
    if (n["internal_contact_offsets"]) {
      if (!two || !out.profile_)
        fail("internal contact mapping requires a 2FG external planning profile");
      auto offsets = n["internal_contact_offsets"];
      fields(offsets, "internal_contact_offsets", {"left", "right"});
      const double left = number(offsets["left"]), right = number(offsets["right"]);
      offsets["left"] = left; offsets["right"] = right;
      const auto &map = out.profile_->map();
      if (!(left > map.leftOffset()) || !(right > map.rightOffset()))
        fail("internal contact faces must lie outside external contact faces");
      if (n["fingertip"]) {
        // Thickness of each CAD contact patch, not a device compensation.
        const double thickness = out.model_ == "2fg14" ? .006 : (aluminum ? .005 : .007);
        if (std::abs(left - map.leftOffset() - thickness) > 1e-10 ||
            std::abs(right - map.rightOffset() - thickness) > 1e-10)
          fail("standard internal contact faces contradict fingertip geometry");
      }
      const double delta = left + right - map.leftOffset() - map.rightOffset();
      if (out.settings_.fingertip_offset_m &&
          std::abs(delta - 4.0 * *out.settings_.fingertip_offset_m) > 1e-10)
        fail("internal contact span contradicts requested device settings");
      const Domain span{map.apertureDomain().minimum + delta,
                        map.apertureDomain().maximum + delta};
      out.internal_map_.emplace(map.law(), map.mechanismDomain(), map.jointDomain(),
          span, map.m0(), 0, 0, 0, 0, 0, left, right);
    }
    auto identity = YAML::Clone(n);
    if ((rg_x || extended) && (!n["resources"].IsMap() || !n["resources"]["fingertip_visual"] ||
                 !n["resources"]["fingertip_collision"]))
      fail("RG accessory geometry requires its local visual and collision resources");
    if (two && n["fingertip"]) {
      if (!n["resources"].IsMap()) fail("standard 2FG geometry requires its local resources");
      const std::vector<const char *> roles = out.model_ == "2fg7"
        ? std::vector<const char *>{"body", "body_low", "body_collision", "finger_base",
                                    "fingertip_visual", "fingertip_collision"}
        : std::vector<const char *>{"body", "body_collision", "finger_base",
                                    "fingertip_visual", "fingertip_collision"};
      for (const char *role : roles)
        if (!n["resources"][role]) fail(std::string("missing standard resource ") + role);
    }
    bool geometry = false, dynamic = false;
    if (n["attachments"]) {
      if (n["fingertip"]) fail("custom attachments replace, not supplement, standard fingertips");
      fields(n["attachments"], "attachments", {"left", "right"});
      for (const char *side : {"left", "right"}) {
        auto a = n["attachments"][side];
        fields(a, std::string("attachments.") + side, {"shape", "size_m", "mesh", "xyz_m", "rpy_rad", "mass_kg"});
        vector3(a, "xyz_m"); vector3(a, "rpy_rad");
        const auto shape = string(a, "shape");
        if (shape == "box") {
          if (a["mesh"]) fail("box cannot also specify mesh");
          vector3(a, "size_m", true);
        } else if (shape == "stl") {
          if (a["size_m"] || a["mass_kg"]) fail("STL supports geometry only; use a box for declared dynamics");
          const auto resource = string(a, "mesh");
          if (resource.find("://") != std::string::npos) fail("mesh must be a local STL file");
          auto path = fs::weakly_canonical(fs::path(directory) / resource);
          auto extension = path.extension().string();
          std::transform(extension.begin(), extension.end(), extension.begin(), ::tolower);
          if (extension != ".stl") fail("only self-contained STL meshes are supported");
          const auto bytes = read(path);
          if (bytes.find("version https://git-lfs.github.com/spec/v1") == 0)
            fail("mesh is an unresolved LFS pointer");
          validateStl(bytes);
          a["mesh"] = path.string();
        } else fail("attachment shape must be box or stl");
        if (a["mass_kg"]) {
          const double mass = number(a["mass_kg"]);
          if (mass <= 0) fail("attachment mass must be positive");
          a["mass_kg"] = mass;
        }
      }
      geometry = true;
      dynamic = n["attachments"]["left"]["mass_kg"] && n["attachments"]["right"]["mass_kg"];
      if (out.profile_) for (const char *side : {"left", "right"}) {
        const auto a = n["attachments"][side];
        if (a["shape"].as<std::string>() == "box") {
          for (auto angle : a["rpy_rad"]) if (number(angle) != 0)
            fail("mapped box fingers require axis-aligned contact faces");
          const auto &map = out.profile_->map();
          // CAD mount center minus half the raw mechanism zero. This is not
          // the device's compensation base used in the settings check above.
          const double base = out.model_ == "2fg7" ? .011 : .017495;
          const double expected = two ? base + number(a["xyz_m"][2]) - number(a["size_m"][2]) / 2
                                      : number(a["size_m"][1]) / 2 - number(a["xyz_m"][1]);
          const double offset = std::string(side) == "left" ? map.leftOffset() : map.rightOffset();
          if (std::abs(expected - offset) > 1e-10)
            fail(std::string(side) + " box contact face contradicts planning map");
          if (out.internal_map_) {
            const double outer = base + number(a["xyz_m"][2]) + number(a["size_m"][2]) / 2;
            const double declared = std::string(side) == "left"
              ? out.internal_map_->leftOffset() : out.internal_map_->rightOffset();
            if (std::abs(outer - declared) > 1e-10)
              fail(std::string(side) + " box outer face contradicts internal contact map");
          }
        }
      }
    }
    if (n["contact_material"]) {
      auto material = n["contact_material"];
      fields(material, "contact_material", {"static_friction", "dynamic_friction", "restitution"});
      for (const char *key : {"static_friction", "dynamic_friction", "restitution"}) {
        const double d = number(material[key]);
        if (d < 0 || d > (std::string(key) == "restitution" ? 1.0 : 2.0))
          fail(std::string(key) + " is out of range");
        material[key] = d;
      }
      if (number(material["dynamic_friction"]) > number(material["static_friction"]))
        fail("dynamic friction exceeds static friction");
    }
    identity = YAML::Clone(n);
    if (n["resources"]) {
      if (!n["resources"].IsMap()) fail("resources must be a map");
      std::set<std::string> seen;
      for (auto entry : n["resources"]) {
        const auto role = entry.first.as<std::string>();
        if (!seen.insert(role).second) fail("duplicate resource role");
        const auto value = entry.second.as<std::string>();
        if (value.find("://") != std::string::npos) fail("resources must be local");
        const auto path = fs::weakly_canonical(fs::path(directory) / value);
        auto ext = path.extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        auto bytes = read(path);
        if (ext == ".stl") validateStl(bytes);
        else if (ext == ".dae") validateDae(bytes);
        else fail("resources support self-contained STL/DAE only");
        n["resources"][role] = path.string();
        identity["resources"][role] = "sha256:" + digest(bytes);
      }
    }
    if (geometry) for (const char *side : {"left", "right"}) {
      auto a = identity["attachments"][side];
      if (a["mesh"]) a["mesh"] = "sha256:" + digest(read(a["mesh"].as<std::string>()));
    }
    out.hash_ = digest(canonical(identity));
    out.yaml_ = YAML::Dump(n);
    out.capabilities_ = {{"settings", bool(n["device_settings"])},
      {"task_control", bool(out.profile_)}, {"custom_geometry", geometry},
      {"internal_span_mapping", bool(out.internal_map_)},
      {"collision_planning", (geometry || bool(n["fingertip"])) && bool(out.profile_)},
      {"custom_dynamics", dynamic && bool(n["contact_material"]) && bool(out.profile_)},
      {"rated_performance", false}};
    return out;
  } catch (const YAML::Exception &e) { fail(std::string("invalid configuration: ") + e.what()); }
}

ToolConfiguration ToolConfiguration::load(const std::string &path, const std::string &expected_model) {
  auto result = parse(read(path), fs::absolute(path).parent_path().string(), false);
  if (!expected_model.empty() && expected_model != result.model()) fail("explicit model differs from configuration");
  return result;
}
ToolConfiguration ToolConfiguration::loadResolved(const std::string &path) {
  try {
    auto n = YAML::Load(read(path));
    unsigned nodes = 0; boundedTree(n, 0, nodes);
    fields(n, "resolved configuration", {"schema_version", "kind", "name", "revision", "model",
      "mounting", "fingertip", "extension", "base_preset", "device_settings", "planning_profile",
      "attachments", "contact_material", "resources", "assembly_hash", "consumer_parameters",
      "capabilities", "physical_verification", "internal_contact_offsets"});
    const auto expected = string(n, "assembly_hash");
    auto consumers = YAML::Clone(n["consumer_parameters"]);
    auto capabilities = YAML::Clone(n["capabilities"]);
    if (consumers && !consumers.IsNull()) {
      fields(consumers, "consumer_parameters", {"task_min_m", "task_max_m", "physical_min", "physical_max",
        "mechanism_at_physical_min", "mechanism_at_physical_max", "geometry_aperture_at_zero_m",
        "raw_linear_min_mm", "raw_linear_max_mm", "contact_center_offset_m",
        "internal_span_min_m", "internal_span_max_m", "internal_span_at_zero_m",
        "internal_contact_center_offset_m"});
      for (auto entry : consumers) entry.second = number(entry.second);
    }
    fields(capabilities, "capabilities", {"settings", "task_control", "custom_geometry", "collision_planning",
      "custom_dynamics", "rated_performance", "internal_span_mapping"});
    for (auto entry : capabilities) entry.second = entry.second.as<bool>();
    // Older schema-1 snapshots without an internal map remain external-only.
    // Never infer a stock map merely because the assembly has a familiar name.
    if (!capabilities["internal_span_mapping"] && !n["internal_contact_offsets"])
      capabilities["internal_span_mapping"] = false;
    if (string(n, "physical_verification") != "not_established")
      fail("a resolver snapshot cannot establish physical verification");
    for (const char *key : {"assembly_hash", "consumer_parameters", "capabilities", "physical_verification"})
      n.remove(key);
    auto result = parse(YAML::Dump(n), fs::absolute(path).parent_path().string(),
                        string(n, "kind") == "standard");
    if (result.assemblyHash() != expected) fail("resolved configuration identity changed");
    const auto verified = YAML::Load(result.resolvedYaml());
    auto derived = YAML::Clone(verified["consumer_parameters"]);
    if (derived && derived.IsMap()) for (auto entry : derived) entry.second = number(entry.second);
    if (canonical(consumers) != canonical(derived) ||
        canonical(capabilities) != canonical(verified["capabilities"]))
      fail("resolved consumer data differs from the contact map");
    return result;
  } catch (const YAML::Exception &e) { fail(std::string("invalid resolution: ") + e.what()); }
}
ToolConfiguration ToolConfiguration::standard(const std::string &directory,
    const std::string &model, const std::string &mounting, const std::string &fingertip,
    const std::string &extension) {
  if (model != "2fg7" && model != "2fg14" && model != "rg2" && model != "rg6") fail("unsupported model");
  const auto expected_tip = model.rfind("2fg", 0) == 0 ? "standard_silicone" : "standard_rubber";
  const bool aluminum = fingertip == "standard_aluminum" && model == "2fg7";
  const bool rg_x = fingertip == "x_rubber" && (model == "rg2" || model == "rg6");
  if (!extension.empty() && extension != "none" && extension != "50mm" && extension != "100mm")
    fail("unsupported extension selection");
  const bool extended = !extension.empty() && extension != "none";
  if (extended && model.rfind("2fg", 0) == 0) fail("catalog extensions require RG fingertips");
  if (!fingertip.empty() && fingertip != expected_tip && !aluminum && !rg_x) fail("unsupported fingertip selection");
  const auto direction = orientation(mounting.empty() ? (model.rfind("2fg", 0) == 0 ? "outward" : "inward") : mounting);
  const auto path = fs::path(directory) / "tool_configurations" /
    (model + (extended ? "_" + extension : "") +
      (aluminum ? "_aluminum_" : rg_x ? "_x_" : extended ? "_standard_" : "_") + direction + ".yaml");
  return parse(read(path), path.parent_path().string(), true);
}
void ToolConfiguration::require(const std::string &capability) const {
  const auto found = capabilities_.find(capability);
  if (found == capabilities_.end()) fail("unknown capability: " + capability);
  if (!found->second) fail("configuration lacks data for " + capability);
}
Domain ToolConfiguration::internalSpanLimits() const {
  require("internal_span_mapping");
  const auto q = profile_->safeJoint();
  return {internal_map_->jointToAperture(q.minimum), internal_map_->jointToAperture(q.maximum)};
}
double ToolConfiguration::planningJointToInternalSpan(double joint) const {
  require("internal_span_mapping");
  // Reuse the external profile's physical collision guard, not its span values.
  profile_->planningJointToAperture(joint);
  return internal_map_->jointToAperture(joint);
}
double ToolConfiguration::internalSpanToPlanningJoint(double span_m) const {
  require("internal_span_mapping");
  const auto limits = internalSpanLimits();
  if (!std::isfinite(span_m) || span_m < limits.minimum || span_m > limits.maximum)
    fail("internal span is outside the safe contact interval");
  const auto q = profile_->safeJoint();
  // Input bounds are strict above; only conversion round-off is bounded here.
  return std::clamp(internal_map_->apertureToJoint(span_m), q.minimum, q.maximum);
}
std::string ToolConfiguration::resolvedYaml() const {
  auto n = YAML::Load(yaml_);
  n["assembly_hash"] = hash_;
  for (const auto &item : capabilities_) n["capabilities"][item.first] = item.second;
  n["physical_verification"] = "not_established";
  if (profile_) {
    const auto &map = profile_->map();
    const auto q = profile_->safeJoint();
    auto p = n["consumer_parameters"];
    p["task_min_m"] = profile_->safeAperture().minimum;
    p["task_max_m"] = profile_->safeAperture().maximum;
    p["physical_min"] = q.minimum;
    p["physical_max"] = q.maximum;
    p["mechanism_at_physical_min"] = map.jointToMechanism(q.minimum);
    p["mechanism_at_physical_max"] = map.jointToMechanism(q.maximum);
    if (map.law() == LawType::TwoFingerLinear) {
      p["geometry_aperture_at_zero_m"] = map.jointToAperture(0.0);
      p["raw_linear_min_mm"] = map.mechanismDomain().minimum * 1000;
      p["raw_linear_max_mm"] = map.mechanismDomain().maximum * 1000;
    }
    // The offset split, unlike span alone, preserves asymmetric grasp centers.
    p["contact_center_offset_m"] = (map.rightOffset() - map.leftOffset()) / 2 *
      (map.law() == LawType::TwoFingerLinear ? 1.0 : -1.0);
    if (internal_map_) {
      const auto limits = internalSpanLimits();
      p["internal_span_min_m"] = limits.minimum;
      p["internal_span_max_m"] = limits.maximum;
      p["internal_span_at_zero_m"] = internal_map_->jointToAperture(0.0);
      p["internal_contact_center_offset_m"] =
        (internal_map_->rightOffset() - internal_map_->leftOffset()) / 2;
    }
  }
  return YAML::Dump(n) + "\n";
}
std::string ToolConfiguration::customYaml() const {
  auto n = YAML::Load(yaml_);
  if (n["kind"].as<std::string>() == "standard") n["base_preset"] = n["name"];
  n["kind"] = "custom";
  return YAML::Dump(n) + "\n";
}
std::string ToolConfiguration::compareSettings(const std::string &text) const {
  require("settings");
  auto actual = YAML::Load(text);
  unsigned nodes = 0; boundedTree(actual, 0, nodes);
  normalizeSettings(actual, model_);
  const auto requested = YAML::Load(yaml_)["device_settings"];
  YAML::Node report;
  bool match = true;
  for (auto entry : requested) {
    const auto key = entry.first.as<std::string>();
    const bool same = actual[key] && std::abs(number(actual[key]) - number(entry.second)) < 1e-10;
    match &= same;
    report["fields"][key]["matches"] = same;
    report["fields"][key]["requested"] = entry.second;
    if (actual[key]) report["fields"][key]["observed"] = actual[key];
  }
  report["matches"] = match;
  report["assembly_hash"] = hash_;
  return YAML::Dump(report) + "\n";
}
}  // namespace onrobot_gripper_description
