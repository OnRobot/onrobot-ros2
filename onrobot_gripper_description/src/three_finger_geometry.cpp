#include <onrobot_gripper_description/three_finger_geometry.hpp>
#include <yaml-cpp/yaml.h>

namespace onrobot_gripper_description {
ThreeFingerGeometry ThreeFingerGeometry::resolved(const std::string &text) {
  const auto c = YAML::Load(text);
  const auto model = c["model"].as<std::string>();
  if (c["schema_version"].as<int>() != 1 || c["family"].as<std::string>() != "three_finger" ||
      (model != "3fg15" && model != "3fg25"))
    throw std::invalid_argument("Invalid resolved 3FG configuration");
  const auto d = c["device_settings"], g = c["geometry"];
  ThreeFingerGeometry result(d["fingertip_position"].as<int>(),
      d["fingertip_diameter_m"].as<double>(),
      model == "3fg15" ? ThreeFingerModel::ThreeFG15 : ThreeFingerModel::ThreeFG25);
  result.pivot_ = g["pivot_radius_m"].as<double>();
  result.arm_ = g["finger_reach_m"].as<double>();
  result.offset_ = g["visual_angle_offset_rad"].as<double>();
  result.opened_ = g["native_open_angle_rad"].as<double>();
  result.closed_ = g["native_closed_angle_rad"].as<double>();
  for (double value : {result.pivot_, result.arm_, result.offset_, result.opened_, result.closed_})
    if (!std::isfinite(value)) throw std::invalid_argument("Non-finite 3FG geometry");
  if (result.pivot_ <= 0 || result.arm_ <= 0 || result.opened_ < 0 ||
      result.closed_ <= result.opened_ || result.closed_ > std::acos(-1.0))
    throw std::invalid_argument("Invalid 3FG geometry bounds");
  return result;
}

ThreeFingerGeometry ThreeFingerGeometry::stock(const std::string &path,
    const std::string &model, int position, const std::string &tip) {
  const auto catalog = YAML::LoadFile(path);
  const auto product = catalog["models"][model];
  if (!product || position < 1 || position > 3 || !product["tips"][tip])
    throw std::invalid_argument("Invalid stock 3FG selection");
  YAML::Node c;
  c["schema_version"] = catalog["schema_version"];
  c["family"] = "three_finger";
  c["model"] = model;
  c["device_settings"]["fingertip_position"] = position;
  c["device_settings"]["fingertip_diameter_m"] = product["tips"][tip]["diameter_m"];
  auto g = c["geometry"];
  g["pivot_radius_m"] = product["pivot_radius_m"];
  g["finger_reach_m"] = product["finger_length_m"].as<double>() +
      (position - 2.5) * product["mounting_step_m"].as<double>();
  g["visual_angle_offset_rad"] = product["visual_angle_offset_rad"];
  g["native_open_angle_rad"] = product["native_open_angle_rad"];
  g["native_closed_angle_rad"] = product["visual_angle_offset_rad"].as<double>() -
      product["visual_closing_angles_rad"][std::to_string(position)].as<double>();
  return resolved(YAML::Dump(c));
}
} // namespace onrobot_gripper_description
