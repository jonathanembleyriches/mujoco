#ifndef THIRD_PARTY_MUJOCO_PLUGIN_BEHAVIOR_BEHAVIOR_RUNTIME_H_
#define THIRD_PARTY_MUJOCO_PLUGIN_BEHAVIOR_BEHAVIOR_RUNTIME_H_

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "behavior_types.h"
#include <mujoco/mujoco.h>

namespace mujoco::plugin::behavior {

enum class OpCode : uint8_t {
  kJmpIfFalse,
  kJmpIfTrue,
  kJmp,
  kJmpIfStepSkip,
  kAction,
};

struct Instruction {
  OpCode opcode = OpCode::kJmp;
  int jump_target = -1;
  int step_skip = 1;

  // Condition evaluation fields
  const double* read_double_ptr = nullptr;
  const float* read_float_ptr = nullptr;
  ConditionOp cond_op = ConditionOp::kGt;
  double cond_val0 = 0.0;
  double cond_val1 = 0.0;

  // Action execution fields
  double* write_double_ptr = nullptr;
  float* write_float_ptr = nullptr;
  ActionOp act_op = ActionOp::kSet;
  uint8_t count = 1;
  double write_val[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  bool EvaluateCondition() const;
  void ExecuteAction() const;
};

class BehaviorRuntime {
 public:
  BehaviorRuntime() = default;
  explicit BehaviorRuntime(std::vector<BehaviorDefinition> behaviors);

  bool LoadFromXmlString(std::string_view xml_string);
  mjModel* LoadModelFromScriptedXml(std::string_view xml_string,
                                    char* error = nullptr, int error_sz = 0);
  bool Bind(const mjModel* m, mjData* d);
  void Step(const mjModel* m, mjData* d);

  // Variable inspection / debugging
  double GetVar(const std::string& name) const;
  void SetVar(const std::string& name, double value);

  // Bytecode inspection
  const std::vector<Instruction>& instructions() const { return instructions_; }
  size_t instruction_count() const { return instructions_.size(); }

  // Global MuJoCo callback installation
  static void InstallGlobalControlCallback(BehaviorRuntime* runtime);
  static void ClearGlobalControlCallback();

 private:
  struct Label {
    int target_pc = -1;
    std::vector<int> pending_jumps;
  };

  Label CreateLabel() { return Label(); }
  void BindLabel(Label* label);
  void EmitJump(Label* label);
  void EmitConditionJump(Instruction instr, Label* label);
  void EmitAction(Instruction instr);

  int GetOrCreateVarIndex(const std::string& name);
  void CollectAllVariables();

  Instruction BindCondition(const ConditionNode& node, const mjModel* m, mjData* d);
  Instruction BindAction(const ActionNode& node, const mjModel* m, mjData* d);

  void CompileCondition(const ConditionNode& node, const mjModel* m, mjData* d,
                        bool jump_on_true, Label* target_label);
  void CompileStatement(const StatementNode& stmt, const mjModel* m, mjData* d);
  void CompileIf(const IfStatement& stmt, const mjModel* m, mjData* d);
  void CompileWhile(const WhileStatement& stmt, const mjModel* m, mjData* d);
  void CompileFor(const ForStatement& stmt, const mjModel* m, mjData* d);
  void CompileSet(const SetStatement& stmt, const mjModel* m, mjData* d);

  std::vector<BehaviorDefinition> behavior_defs_;
  std::vector<double> vars_;
  std::unordered_map<std::string, int> var_indices_;
  std::vector<Instruction> instructions_;
  bool is_bound_ = false;

  const mjModel* bound_model_ = nullptr;
  mjData* bound_data_ = nullptr;
};

}  // namespace mujoco::plugin::behavior

#endif  // THIRD_PARTY_MUJOCO_PLUGIN_BEHAVIOR_BEHAVIOR_RUNTIME_H_
