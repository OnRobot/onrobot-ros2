#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace onrobot_gripper_description {

enum class ThreeFingerModel { ThreeFG15, ThreeFG25 };

// Standard 3FG geometry. Diameter is the inscribed circle between the tips,
// not twice a finger's travel. The native angle increases towards closure.
class ThreeFingerGeometry {
public:
  // Load numeric geometry from the canonical catalog or Python resolver output.
  static ThreeFingerGeometry stock(const std::string &catalog, const std::string &model,
                                   int position, const std::string &tip);
  static ThreeFingerGeometry resolved(const std::string &yaml);
  double physicalMinimum() const { return visualOffset() - closedAngle(); }
  double physicalMaximum() const { return visualOffset() - openAngle(); }
  double physicalToDiameter(double joint, bool internal = false) const {
    if (!std::isfinite(joint) || joint < physicalMinimum() || joint > physicalMaximum())
      throw std::invalid_argument("3FG physical target is outside the selected joint range");
    const double external = diameter(visualOffset() - joint);
    if (!internal && external < 0)
      throw std::invalid_argument("3FG target has negative external diameter");
    return external + (internal ? 2 * tip_ : 0);
  }
  double diameterToPhysical(double value, bool internal = false) const {
    const double external = value - (internal ? 2 * tip_ : 0);
    if (!std::isfinite(value) || value < 0 ||
        external < diameter(closedAngle()) - 1e-12 || external > maximum() + 1e-12)
      throw std::invalid_argument("3FG diameter is outside the selected geometry");
    return visualOffset() - angle(external);
  }
  ThreeFingerGeometry(int position = 3, double tip_diameter_m = .0165,
                      ThreeFingerModel model = ThreeFingerModel::ThreeFG25)
      : model_(model),
        pivot_(model == ThreeFingerModel::ThreeFG15 ? .030 : .037),
        arm_(model == ThreeFingerModel::ThreeFG15
                 ? .049 + (position - 2.5) * .009
                 : .0426 + (position - 2.5) * .012),
        tip_(tip_diameter_m),
        opened_(model == ThreeFingerModel::ThreeFG15 ? 0 : .08726646259971647),
        offset_(model == ThreeFingerModel::ThreeFG15 ? 2.84488898038469 : 2.70526),
        closed_(model == ThreeFingerModel::ThreeFG15 ? 3.141592653589793
                                                    : 2.705260340591211) {
    if (position < 1 || position > 3 || !std::isfinite(tip_) || tip_ <= 0 ||
        tip_ >= .04)
      throw std::invalid_argument("Invalid 3FG fingertip configuration");
  }
  double diameter(double angle) const {
    return 2 * std::sqrt(pivot_ * pivot_ + arm_ * arm_ +
                         2 * pivot_ * arm_ * std::cos(angle)) -
           tip_;
  }
  double angle(double diameter_m) const {
    const double radius = (diameter_m + tip_) / 2;
    return std::acos(std::clamp(
        (radius * radius - pivot_ * pivot_ - arm_ * arm_) / (2 * pivot_ * arm_),
        -1.0, 1.0));
  }
  double openAngle() const {
    return opened_;
  }
  double closedAngle() const { return closed_; }
  // A mounted carrier may touch its neighbours before the mechanism endpoint.
  // The description owns this bound; the diameter conversion stays unchanged.
  void limitClosure(double native_angle) {
    if (!std::isfinite(native_angle) || native_angle <= openAngle() ||
        native_angle > closed_ + 1e-6)
      throw std::invalid_argument("Invalid 3FG description closing limit");
    closed_ = std::min(closed_, native_angle);
  }
  double visualOffset() const {
    // 3FG15: derive native zero from the middle finger's CAD yaw (-1.8675).
    return offset_;
  }
  double minimum() const { return std::max(0.0, diameter(closedAngle())); }
  double tipDiameter() const { return tip_; }
  double maximum() const { return diameter(openAngle()); }

private:
  ThreeFingerModel model_;
  double pivot_, arm_, tip_, opened_, offset_, closed_;
};

} // namespace onrobot_gripper_description
