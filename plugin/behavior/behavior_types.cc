#include "behavior_types.h"

#include <sstream>
#include <string>
#include <vector>

namespace mujoco::plugin::behavior {

TargetType ParseTargetType(const std::string& str) {
  if (str == "sensor") return TargetType::kSensor;
  if (str == "joint") return TargetType::kJoint;
  if (str == "actuator" || str == "motor") return TargetType::kActuator;
  if (str == "geom") return TargetType::kGeom;
  if (str == "site") return TargetType::kSite;
  if (str == "body") return TargetType::kBody;
  if (str == "light") return TargetType::kLight;
  if (str == "var") return TargetType::kVar;
  if (str == "time") return TargetType::kTime;
  return TargetType::kUnknown;
}

ConditionOp ParseConditionOp(const std::string& str) {
  if (str == "gt" || str == ">") return ConditionOp::kGt;
  if (str == "lt" || str == "<") return ConditionOp::kLt;
  if (str == "ge" || str == ">=") return ConditionOp::kGe;
  if (str == "le" || str == "<=") return ConditionOp::kLe;
  if (str == "eq" || str == "==") return ConditionOp::kEq;
  if (str == "ne" || str == "!=") return ConditionOp::kNe;
  if (str == "in_range" || str == "range") return ConditionOp::kInRange;
  if (str == "out_range") return ConditionOp::kOutRange;
  return ConditionOp::kGt;
}

ActionOp ParseActionOp(const std::string& str) {
  if (str == "set" || str == "=") return ActionOp::kSet;
  if (str == "add" || str == "+=" || str == "+") return ActionOp::kAdd;
  if (str == "scale" || str == "*=" || str == "*") return ActionOp::kScale;
  if (str == "clamp") return ActionOp::kClamp;
  return ActionOp::kSet;
}

std::vector<double> ParseDoubleVector(const std::string& str) {
  std::vector<double> result;
  std::stringstream ss(str);
  double val;
  while (ss >> val) {
    result.push_back(val);
  }
  return result;
}

}  // namespace mujoco::plugin::behavior
