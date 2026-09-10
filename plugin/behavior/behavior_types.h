#ifndef THIRD_PARTY_MUJOCO_PLUGIN_BEHAVIOR_BEHAVIOR_TYPES_H_
#define THIRD_PARTY_MUJOCO_PLUGIN_BEHAVIOR_BEHAVIOR_TYPES_H_

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace mujoco::plugin::behavior {

enum class TargetType {
  kUnknown,
  kSensor,
  kJoint,
  kActuator,
  kGeom,
  kSite,
  kBody,
  kLight,
  kVar,
  kTime,
};

enum class ConditionOp {
  kGt,        // >
  kLt,        // <
  kGe,        // >=
  kLe,        // <=
  kEq,        // ==
  kNe,        // !=
  kInRange,   // [min, max]
  kOutRange,  // outside [min, max]
};

enum class ActionOp {
  kSet,    // target = value
  kAdd,    // target += value
  kScale,  // target *= value
  kClamp,  // clamp(target, min, max)
};

enum class LogicType {
  kCondition,
  kAnd,
  kOr,
  kNot,
};

struct ConditionNode {
  LogicType logic_type = LogicType::kCondition;
  TargetType target_type = TargetType::kUnknown;
  std::string name;
  std::string field = "data";
  int index = 0;
  ConditionOp op = ConditionOp::kGt;
  std::vector<double> values;  // 1 value for thresholds, 2 values for ranges

  std::vector<std::unique_ptr<ConditionNode>> children;
  int step_skip = 1;
  double period = 0.0;
};

struct ActionNode {
  TargetType target_type = TargetType::kUnknown;
  std::string name;
  std::string field = "ctrl";
  int index = -1;  // -1 means entire array (e.g. RGBA [4]), >= 0 means specific index
  ActionOp op = ActionOp::kSet;
  std::vector<double> values;
};

class StatementNode {
 public:
  virtual ~StatementNode() = default;
};

struct IfBranch {
  std::unique_ptr<ConditionNode> condition;
  std::vector<ActionNode> actions;
};

class IfStatement : public StatementNode {
 public:
  IfStatement(std::unique_ptr<ConditionNode> if_condition,
              std::vector<ActionNode> then_actions,
              std::vector<IfBranch> elif_branches,
              std::vector<ActionNode> else_actions,
              int step_skip = 1,
              double period = 0.0)
      : if_condition_(std::move(if_condition)),
        then_actions_(std::move(then_actions)),
        elif_branches_(std::move(elif_branches)),
        else_actions_(std::move(else_actions)),
        step_skip_(step_skip),
        period_(period) {}

  const ConditionNode* if_condition() const { return if_condition_.get(); }
  const std::vector<ActionNode>& then_actions() const { return then_actions_; }
  const std::vector<IfBranch>& elif_branches() const { return elif_branches_; }
  const std::vector<ActionNode>& else_actions() const { return else_actions_; }
  int step_skip() const { return step_skip_; }
  double period() const { return period_; }

 private:
  std::unique_ptr<ConditionNode> if_condition_;
  std::vector<ActionNode> then_actions_;
  std::vector<IfBranch> elif_branches_;
  std::vector<ActionNode> else_actions_;
  int step_skip_ = 1;
  double period_ = 0.0;
};

class WhileStatement : public StatementNode {
 public:
  WhileStatement(std::unique_ptr<ConditionNode> condition,
                 std::vector<ActionNode> actions,
                 int max_iterations = 1000)
      : condition_(std::move(condition)),
        actions_(std::move(actions)),
        max_iterations_(max_iterations) {}

  const ConditionNode* condition() const { return condition_.get(); }
  const std::vector<ActionNode>& actions() const { return actions_; }
  int max_iterations() const { return max_iterations_; }

 private:
  std::unique_ptr<ConditionNode> condition_;
  std::vector<ActionNode> actions_;
  int max_iterations_;
};

class ForStatement : public StatementNode {
 public:
  ForStatement(std::string var_name, double from, double to, double step,
               std::vector<ActionNode> actions)
      : var_name_(std::move(var_name)),
        from_(from),
        to_(to),
        step_(step),
        actions_(std::move(actions)) {}

  const std::string& var_name() const { return var_name_; }
  double from() const { return from_; }
  double to() const { return to_; }
  double step() const { return step_; }
  const std::vector<ActionNode>& actions() const { return actions_; }

 private:
  std::string var_name_;
  double from_;
  double to_;
  double step_;
  std::vector<ActionNode> actions_;
};

class SetStatement : public StatementNode {
 public:
  explicit SetStatement(ActionNode action) : action_(std::move(action)) {}
  const ActionNode& action() const { return action_; }

 private:
  ActionNode action_;
};

struct BehaviorDefinition {
  std::string name;
  int step_skip = 1;      // Execution frequency in multiples of timestep (every N steps)
  double period = 0.0;    // Execution period in seconds (if > 0, sets step_skip = round(period / timestep))
  std::unordered_map<std::string, double> default_vars;
  std::vector<std::unique_ptr<StatementNode>> statements;
};

TargetType ParseTargetType(const std::string& str);
ConditionOp ParseConditionOp(const std::string& str);
ActionOp ParseActionOp(const std::string& str);
std::vector<double> ParseDoubleVector(const std::string& str);

}  // namespace mujoco::plugin::behavior

#endif  // THIRD_PARTY_MUJOCO_PLUGIN_BEHAVIOR_BEHAVIOR_TYPES_H_
