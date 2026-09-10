#include "behavior_runtime.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "behavior_parser.h"
#include "behavior_types.h"
#include <mujoco/mujoco.h>

namespace mujoco::plugin::behavior {

namespace {
static BehaviorRuntime* g_active_runtime = nullptr;

static void GlobalControlCallback(const mjModel* m, mjData* d) {
  if (g_active_runtime) {
    g_active_runtime->Step(m, d);
  }
}
}  // namespace

bool Instruction::EvaluateCondition() const {
  double val = 0.0;
  if (read_double_ptr) {
    val = *read_double_ptr;
  } else if (read_float_ptr) {
    val = static_cast<double>(*read_float_ptr);
  } else {
    return false;
  }

  switch (cond_op) {
    case ConditionOp::kGt:
      return val > cond_val0;
    case ConditionOp::kLt:
      return val < cond_val0;
    case ConditionOp::kGe:
      return val >= cond_val0;
    case ConditionOp::kLe:
      return val <= cond_val0;
    case ConditionOp::kEq:
      return std::abs(val - cond_val0) < 1e-6;
    case ConditionOp::kNe:
      return std::abs(val - cond_val0) >= 1e-6;
    case ConditionOp::kInRange:
      return val >= cond_val0 && val <= cond_val1;
    case ConditionOp::kOutRange:
      return val < cond_val0 || val > cond_val1;
  }
  return false;
}

void Instruction::ExecuteAction() const {
  if (write_float_ptr) {
    for (int i = 0; i < count; ++i) {
      float v = static_cast<float>(write_val[i]);
      switch (act_op) {
        case ActionOp::kSet:
          write_float_ptr[i] = v;
          break;
        case ActionOp::kAdd:
          write_float_ptr[i] += v;
          break;
        case ActionOp::kScale:
          write_float_ptr[i] *= v;
          break;
        case ActionOp::kClamp: {
          float min_v = static_cast<float>(write_val[0]);
          float max_v = static_cast<float>(write_val[1]);
          if (write_float_ptr[i] < min_v) write_float_ptr[i] = min_v;
          if (write_float_ptr[i] > max_v) write_float_ptr[i] = max_v;
          break;
        }
      }
    }
    return;
  }

  if (write_double_ptr) {
    for (int i = 0; i < count; ++i) {
      double v = write_val[i];
      switch (act_op) {
        case ActionOp::kSet:
          write_double_ptr[i] = v;
          break;
        case ActionOp::kAdd:
          write_double_ptr[i] += v;
          break;
        case ActionOp::kScale:
          write_double_ptr[i] *= v;
          break;
        case ActionOp::kClamp: {
          double min_v = write_val[0];
          double max_v = write_val[1];
          if (write_double_ptr[i] < min_v) write_double_ptr[i] = min_v;
          if (write_double_ptr[i] > max_v) write_double_ptr[i] = max_v;
          break;
        }
      }
    }
  }
}

BehaviorRuntime::BehaviorRuntime(std::vector<BehaviorDefinition> behaviors)
    : behavior_defs_(std::move(behaviors)) {}

bool BehaviorRuntime::LoadFromXmlString(std::string_view xml_string) {
  behavior_defs_ = BehaviorParser::ParseXmlString(xml_string);
  is_bound_ = false;
  return !behavior_defs_.empty();
}

mjModel* BehaviorRuntime::LoadModelFromScriptedXml(std::string_view xml_string,
                                                   char* error, int error_sz) {
  std::string clean_xml;
  std::vector<BehaviorDefinition> behaviors;
  if (!BehaviorParser::ExtractAndStripBehaviors(xml_string, &clean_xml, &behaviors)) {
    if (error && error_sz > 0) snprintf(error, error_sz, "Failed to parse behavior XML");
    return nullptr;
  }

  behavior_defs_ = std::move(behaviors);
  is_bound_ = false;

  mjSpec* spec = mj_parseXMLString(clean_xml.c_str(), nullptr, error, error_sz);
  if (!spec) return nullptr;

  mjModel* model = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  return model;
}

void BehaviorRuntime::BindLabel(Label* label) {
  label->target_pc = static_cast<int>(instructions_.size());
  for (int jump_idx : label->pending_jumps) {
    instructions_[jump_idx].jump_target = label->target_pc;
  }
  label->pending_jumps.clear();
}

void BehaviorRuntime::EmitJump(Label* label) {
  Instruction instr;
  instr.opcode = OpCode::kJmp;
  if (label->target_pc >= 0) {
    instr.jump_target = label->target_pc;
  } else {
    label->pending_jumps.push_back(static_cast<int>(instructions_.size()));
  }
  instructions_.push_back(instr);
}

void BehaviorRuntime::EmitConditionJump(Instruction instr, Label* label) {
  if (label->target_pc >= 0) {
    instr.jump_target = label->target_pc;
  } else {
    label->pending_jumps.push_back(static_cast<int>(instructions_.size()));
  }
  instructions_.push_back(instr);
}

void BehaviorRuntime::EmitAction(Instruction instr) {
  instructions_.push_back(instr);
}

int BehaviorRuntime::GetOrCreateVarIndex(const std::string& name) {
  auto it = var_indices_.find(name);
  if (it != var_indices_.end()) {
    return it->second;
  }
  int idx = static_cast<int>(vars_.size());
  vars_.push_back(0.0);
  var_indices_[name] = idx;
  return idx;
}

void BehaviorRuntime::CollectAllVariables() {
  auto collect_cond_vars = [this](auto& self, const ConditionNode& node) -> void {
    if (node.target_type == TargetType::kVar) {
      GetOrCreateVarIndex(node.name);
    }
    for (const auto& child : node.children) {
      self(self, *child);
    }
  };

  auto collect_act_vars = [this](const ActionNode& act) {
    if (act.target_type == TargetType::kVar) {
      GetOrCreateVarIndex(act.name);
    }
  };

  for (const auto& def : behavior_defs_) {
    for (const auto& [var_name, default_val] : def.default_vars) {
      int idx = GetOrCreateVarIndex(var_name);
      vars_[idx] = default_val;
    }
    for (const auto& stmt : def.statements) {
      if (const auto* if_stmt = dynamic_cast<const IfStatement*>(stmt.get())) {
        if (if_stmt->if_condition()) {
          collect_cond_vars(collect_cond_vars, *if_stmt->if_condition());
        }
        for (const auto& act : if_stmt->then_actions()) collect_act_vars(act);
        for (const auto& branch : if_stmt->elif_branches()) {
          if (branch.condition) {
            collect_cond_vars(collect_cond_vars, *branch.condition);
          }
          for (const auto& act : branch.actions) collect_act_vars(act);
        }
        for (const auto& act : if_stmt->else_actions()) collect_act_vars(act);
      } else if (const auto* while_stmt = dynamic_cast<const WhileStatement*>(stmt.get())) {
        if (while_stmt->condition()) {
          collect_cond_vars(collect_cond_vars, *while_stmt->condition());
        }
        for (const auto& act : while_stmt->actions()) collect_act_vars(act);
      } else if (const auto* for_stmt = dynamic_cast<const ForStatement*>(stmt.get())) {
        GetOrCreateVarIndex(for_stmt->var_name());
        for (const auto& act : for_stmt->actions()) collect_act_vars(act);
      } else if (const auto* set_stmt = dynamic_cast<const SetStatement*>(stmt.get())) {
        collect_act_vars(set_stmt->action());
      }
    }
  }
}

Instruction BehaviorRuntime::BindCondition(const ConditionNode& node,
                                           const mjModel* m, mjData* d) {
  Instruction instr;
  instr.cond_op = node.op;
  if (!node.values.empty()) {
    instr.cond_val0 = node.values[0];
    if (node.values.size() > 1) {
      instr.cond_val1 = node.values[1];
    }
  }

  switch (node.target_type) {
    case TargetType::kSensor: {
      int id = mj_name2id(m, mjOBJ_SENSOR, node.name.c_str());
      if (id >= 0 && id < m->nsensor) {
        int adr = m->sensor_adr[id] + node.index;
        instr.read_double_ptr = &d->sensordata[adr];
      }
      break;
    }
    case TargetType::kJoint: {
      int id = mj_name2id(m, mjOBJ_JOINT, node.name.c_str());
      if (id >= 0 && id < m->njnt) {
        if (node.field == "qvel") {
          instr.read_double_ptr = &d->qvel[m->jnt_dofadr[id] + node.index];
        } else if (node.field == "qfrc_applied") {
          instr.read_double_ptr = &d->qfrc_applied[m->jnt_dofadr[id] + node.index];
        } else {
          instr.read_double_ptr = &d->qpos[m->jnt_qposadr[id] + node.index];
        }
      }
      break;
    }
    case TargetType::kActuator: {
      int id = mj_name2id(m, mjOBJ_ACTUATOR, node.name.c_str());
      if (id >= 0 && id < m->nu) {
        if (node.field == "force") {
          instr.read_double_ptr = &d->actuator_force[id];
        } else if (node.field == "length") {
          instr.read_double_ptr = &d->actuator_length[id];
        } else if (node.field == "velocity") {
          instr.read_double_ptr = &d->actuator_velocity[id];
        } else {
          instr.read_double_ptr = &d->ctrl[id];
        }
      }
      break;
    }
    case TargetType::kGeom: {
      int id = mj_name2id(m, mjOBJ_GEOM, node.name.c_str());
      if (id >= 0 && id < m->ngeom) {
        if (node.field == "xpos") {
          instr.read_double_ptr = &d->geom_xpos[3 * id + node.index];
        } else {
          instr.read_float_ptr = (node.index >= 0 && node.index < 4)
                                     ? &m->geom_rgba[4 * id + node.index]
                                     : &m->geom_rgba[4 * id];
        }
      }
      break;
    }
    case TargetType::kSite: {
      int id = mj_name2id(m, mjOBJ_SITE, node.name.c_str());
      if (id >= 0 && id < m->nsite) {
        if (node.field == "xpos") {
          instr.read_double_ptr = &d->site_xpos[3 * id + node.index];
        } else {
          instr.read_float_ptr = (node.index >= 0 && node.index < 4)
                                     ? &m->site_rgba[4 * id + node.index]
                                     : &m->site_rgba[4 * id];
        }
      }
      break;
    }
    case TargetType::kTime: {
      instr.read_double_ptr = &d->time;
      break;
    }
    case TargetType::kVar: {
      int idx = GetOrCreateVarIndex(node.name);
      if (idx >= 0 && idx < static_cast<int>(vars_.size())) {
        instr.read_double_ptr = &vars_[idx];
      }
      break;
    }
    default:
      break;
  }

  return instr;
}

Instruction BehaviorRuntime::BindAction(const ActionNode& node,
                                        const mjModel* m, mjData* d) {
  Instruction instr;
  instr.opcode = OpCode::kAction;
  instr.act_op = node.op;
  int n_val = std::min(static_cast<int>(node.values.size()), 6);
  for (int i = 0; i < n_val; ++i) {
    instr.write_val[i] = node.values[i];
  }
  instr.count = static_cast<uint8_t>(n_val);

  switch (node.target_type) {
    case TargetType::kGeom: {
      int id = mj_name2id(m, mjOBJ_GEOM, node.name.c_str());
      if (id >= 0 && id < m->ngeom) {
        if (node.field == "rgba") {
          if (node.index >= 0 && node.index < 4) {
            instr.write_float_ptr = &const_cast<mjModel*>(m)->geom_rgba[4 * id + node.index];
            instr.count = 1;
          } else {
            instr.write_float_ptr = &const_cast<mjModel*>(m)->geom_rgba[4 * id];
            instr.count = std::min(static_cast<uint8_t>(4), instr.count);
          }
        } else if (node.field == "pos") {
          instr.write_double_ptr = &const_cast<mjModel*>(m)->geom_pos[3 * id];
          instr.count = std::min(static_cast<uint8_t>(3), instr.count);
        } else if (node.field == "size") {
          instr.write_double_ptr = &const_cast<mjModel*>(m)->geom_size[3 * id];
          instr.count = std::min(static_cast<uint8_t>(3), instr.count);
        }
      }
      break;
    }
    case TargetType::kSite: {
      int id = mj_name2id(m, mjOBJ_SITE, node.name.c_str());
      if (id >= 0 && id < m->nsite) {
        if (node.field == "rgba") {
          if (node.index >= 0 && node.index < 4) {
            instr.write_float_ptr = &const_cast<mjModel*>(m)->site_rgba[4 * id + node.index];
            instr.count = 1;
          } else {
            instr.write_float_ptr = &const_cast<mjModel*>(m)->site_rgba[4 * id];
            instr.count = std::min(static_cast<uint8_t>(4), instr.count);
          }
        } else if (node.field == "pos") {
          instr.write_double_ptr = &const_cast<mjModel*>(m)->site_pos[3 * id];
          instr.count = std::min(static_cast<uint8_t>(3), instr.count);
        } else if (node.field == "size") {
          instr.write_double_ptr = &const_cast<mjModel*>(m)->site_size[3 * id];
          instr.count = std::min(static_cast<uint8_t>(3), instr.count);
        }
      }
      break;
    }
    case TargetType::kActuator: {
      int id = mj_name2id(m, mjOBJ_ACTUATOR, node.name.c_str());
      if (id >= 0 && id < m->nu) {
        instr.write_double_ptr = &d->ctrl[id];
        instr.count = 1;
      }
      break;
    }
    case TargetType::kJoint: {
      int id = mj_name2id(m, mjOBJ_JOINT, node.name.c_str());
      if (id >= 0 && id < m->njnt) {
        if (node.field == "qpos") {
          int adr = m->jnt_qposadr[id] + (node.index >= 0 ? node.index : 0);
          instr.write_double_ptr = &d->qpos[adr];
        } else if (node.field == "qvel") {
          int adr = m->jnt_dofadr[id] + (node.index >= 0 ? node.index : 0);
          instr.write_double_ptr = &d->qvel[adr];
        } else {
          int adr = m->jnt_dofadr[id] + (node.index >= 0 ? node.index : 0);
          instr.write_double_ptr = &d->qfrc_applied[adr];
        }
        instr.count = 1;
      }
      break;
    }
    case TargetType::kBody: {
      int id = mj_name2id(m, mjOBJ_BODY, node.name.c_str());
      if (id >= 0 && id < m->nbody) {
        int adr = 6 * id + (node.index >= 0 ? node.index : 0);
        instr.write_double_ptr = &d->xfrc_applied[adr];
        instr.count = (node.index >= 0) ? 1 : 6;
      }
      break;
    }
    case TargetType::kVar: {
      int idx = GetOrCreateVarIndex(node.name);
      if (idx >= 0 && idx < static_cast<int>(vars_.size())) {
        instr.write_double_ptr = &vars_[idx];
        instr.count = 1;
      }
      break;
    }
    default:
      break;
  }

  return instr;
}

void BehaviorRuntime::CompileCondition(const ConditionNode& node,
                                       const mjModel* m, mjData* d,
                                       bool jump_on_true,
                                       Label* target_label) {
  if (node.logic_type == LogicType::kCondition) {
    Instruction instr = BindCondition(node, m, d);
    instr.opcode = jump_on_true ? OpCode::kJmpIfTrue : OpCode::kJmpIfFalse;
    EmitConditionJump(instr, target_label);
    return;
  }

  if (node.logic_type == LogicType::kNot) {
    if (!node.children.empty()) {
      CompileCondition(*node.children[0], m, d, !jump_on_true, target_label);
    }
    return;
  }

  if (node.logic_type == LogicType::kAnd) {
    if (!jump_on_true) {
      // Short-circuit: if ANY child is false, jump to target_label
      for (const auto& child : node.children) {
        CompileCondition(*child, m, d, false, target_label);
      }
    } else {
      // Must all be true to jump to target_label
      Label fail_label = CreateLabel();
      for (size_t i = 0; i < node.children.size(); ++i) {
        if (i + 1 < node.children.size()) {
          CompileCondition(*node.children[i], m, d, false, &fail_label);
        } else {
          CompileCondition(*node.children[i], m, d, true, target_label);
        }
      }
      BindLabel(&fail_label);
    }
    return;
  }

  if (node.logic_type == LogicType::kOr) {
    if (jump_on_true) {
      // Short-circuit: if ANY child is true, jump to target_label
      for (const auto& child : node.children) {
        CompileCondition(*child, m, d, true, target_label);
      }
    } else {
      // Must all be false to jump to target_label
      Label pass_label = CreateLabel();
      for (size_t i = 0; i < node.children.size(); ++i) {
        if (i + 1 < node.children.size()) {
          CompileCondition(*node.children[i], m, d, true, &pass_label);
        } else {
          CompileCondition(*node.children[i], m, d, false, target_label);
        }
      }
      BindLabel(&pass_label);
    }
    return;
  }
}

void BehaviorRuntime::CompileIf(const IfStatement& stmt, const mjModel* m, mjData* d) {
  Label end_if = CreateLabel();
  Label next_branch = CreateLabel();

  int effective_step_skip = stmt.step_skip();
  double effective_period = stmt.period();
  if (effective_step_skip <= 1 && effective_period <= 0.0 && stmt.if_condition()) {
    effective_step_skip = stmt.if_condition()->step_skip;
    effective_period = stmt.if_condition()->period;
  }
  if (effective_period > 0.0 && m->opt.timestep > 0.0) {
    effective_step_skip = std::max(1, static_cast<int>(std::round(effective_period / m->opt.timestep)));
  }

  if (effective_step_skip > 1) {
    Instruction skip_instr;
    skip_instr.opcode = OpCode::kJmpIfStepSkip;
    skip_instr.step_skip = effective_step_skip;
    EmitConditionJump(skip_instr, &end_if);
  }

  // If condition
  if (stmt.if_condition()) {
    CompileCondition(*stmt.if_condition(), m, d, false, &next_branch);
  }
  for (const auto& act : stmt.then_actions()) {
    EmitAction(BindAction(act, m, d));
  }
  EmitJump(&end_if);

  // Elif branches
  for (const auto& branch : stmt.elif_branches()) {
    BindLabel(&next_branch);
    next_branch = CreateLabel();
    if (branch.condition) {
      CompileCondition(*branch.condition, m, d, false, &next_branch);
    }
    for (const auto& act : branch.actions) {
      EmitAction(BindAction(act, m, d));
    }
    EmitJump(&end_if);
  }

  // Else branch
  BindLabel(&next_branch);
  for (const auto& act : stmt.else_actions()) {
    EmitAction(BindAction(act, m, d));
  }

  BindLabel(&end_if);
}

void BehaviorRuntime::CompileWhile(const WhileStatement& stmt, const mjModel* m, mjData* d) {
  Label loop_start = CreateLabel();
  Label loop_end = CreateLabel();

  BindLabel(&loop_start);
  if (stmt.condition()) {
    CompileCondition(*stmt.condition(), m, d, false, &loop_end);
  }
  for (const auto& act : stmt.actions()) {
    EmitAction(BindAction(act, m, d));
  }
  EmitJump(&loop_start);
  BindLabel(&loop_end);
}

void BehaviorRuntime::CompileFor(const ForStatement& stmt, const mjModel* m, mjData* d) {
  int var_idx = GetOrCreateVarIndex(stmt.var_name());
  double* var_ptr = &vars_[var_idx];

  // Initialize loop variable
  Instruction init_act;
  init_act.opcode = OpCode::kAction;
  init_act.write_double_ptr = var_ptr;
  init_act.act_op = ActionOp::kSet;
  init_act.count = 1;
  init_act.write_val[0] = stmt.from();
  EmitAction(init_act);

  Label loop_start = CreateLabel();
  Label loop_end = CreateLabel();
  BindLabel(&loop_start);

  // Loop termination condition
  Instruction cond_instr;
  cond_instr.opcode = OpCode::kJmpIfFalse;
  cond_instr.read_double_ptr = var_ptr;
  cond_instr.cond_op = (stmt.step() >= 0) ? ConditionOp::kLe : ConditionOp::kGe;
  cond_instr.cond_val0 = stmt.to();
  EmitConditionJump(cond_instr, &loop_end);

  // Loop body
  for (const auto& act : stmt.actions()) {
    EmitAction(BindAction(act, m, d));
  }

  // Step increment
  Instruction step_act;
  step_act.opcode = OpCode::kAction;
  step_act.write_double_ptr = var_ptr;
  step_act.act_op = ActionOp::kAdd;
  step_act.count = 1;
  step_act.write_val[0] = stmt.step();
  EmitAction(step_act);

  EmitJump(&loop_start);
  BindLabel(&loop_end);
}

void BehaviorRuntime::CompileSet(const SetStatement& stmt, const mjModel* m, mjData* d) {
  EmitAction(BindAction(stmt.action(), m, d));
}

void BehaviorRuntime::CompileStatement(const StatementNode& stmt, const mjModel* m, mjData* d) {
  if (const auto* if_stmt = dynamic_cast<const IfStatement*>(&stmt)) {
    CompileIf(*if_stmt, m, d);
  } else if (const auto* while_stmt = dynamic_cast<const WhileStatement*>(&stmt)) {
    CompileWhile(*while_stmt, m, d);
  } else if (const auto* for_stmt = dynamic_cast<const ForStatement*>(&stmt)) {
    CompileFor(*for_stmt, m, d);
  } else if (const auto* set_stmt = dynamic_cast<const SetStatement*>(&stmt)) {
    CompileSet(*set_stmt, m, d);
  }
}

bool BehaviorRuntime::Bind(const mjModel* m, mjData* d) {
  if (!m || !d) return false;

  bound_model_ = m;
  bound_data_ = d;
  instructions_.clear();
  vars_.clear();
  var_indices_.clear();

  // 1. Scan and register all variables so vector memory is fixed
  CollectAllVariables();

  // 2. Compile definitions into flat instructions
  for (const auto& def : behavior_defs_) {
    int effective_step_skip = def.step_skip;
    if (def.period > 0.0 && m->opt.timestep > 0.0) {
      effective_step_skip = std::max(1, static_cast<int>(std::round(def.period / m->opt.timestep)));
    }
    Label end_behavior = CreateLabel();
    if (effective_step_skip > 1) {
      Instruction skip_instr;
      skip_instr.opcode = OpCode::kJmpIfStepSkip;
      skip_instr.step_skip = effective_step_skip;
      EmitConditionJump(skip_instr, &end_behavior);
    }

    for (const auto& stmt : def.statements) {
      CompileStatement(*stmt, m, d);
    }

    if (effective_step_skip > 1) {
      BindLabel(&end_behavior);
    }
  }

  is_bound_ = true;
  return true;
}

void BehaviorRuntime::Step(const mjModel* m, mjData* d) {
  if (!is_bound_ || bound_model_ != m || bound_data_ != d) {
    if (!Bind(m, d)) return;
  }

  double dt = m->opt.timestep > 1e-9 ? m->opt.timestep : 0.002;
  int64_t current_step = static_cast<int64_t>(std::round(d->time / dt));

  int pc = 0;
  const int n = static_cast<int>(instructions_.size());
  int steps_taken = 0;
  constexpr int kMaxSteps = 100000;

  while (pc >= 0 && pc < n && steps_taken++ < kMaxSteps) {
    const auto& instr = instructions_[pc];
    switch (instr.opcode) {
      case OpCode::kJmpIfStepSkip:
        if (instr.step_skip > 1 && (current_step % instr.step_skip != 0)) {
          pc = instr.jump_target;
          continue;
        }
        break;

      case OpCode::kJmpIfFalse:
        if (!instr.EvaluateCondition()) {
          pc = instr.jump_target;
          continue;
        }
        break;

      case OpCode::kJmpIfTrue:
        if (instr.EvaluateCondition()) {
          pc = instr.jump_target;
          continue;
        }
        break;

      case OpCode::kJmp:
        pc = instr.jump_target;
        continue;

      case OpCode::kAction:
        instr.ExecuteAction();
        break;
    }
    pc++;
  }
}

double BehaviorRuntime::GetVar(const std::string& name) const {
  auto it = var_indices_.find(name);
  if (it != var_indices_.end() && it->second < static_cast<int>(vars_.size())) {
    return vars_[it->second];
  }
  return 0.0;
}

void BehaviorRuntime::SetVar(const std::string& name, double value) {
  auto it = var_indices_.find(name);
  if (it != var_indices_.end() && it->second < static_cast<int>(vars_.size())) {
    vars_[it->second] = value;
  }
}

void BehaviorRuntime::InstallGlobalControlCallback(BehaviorRuntime* runtime) {
  g_active_runtime = runtime;
  mjcb_control = GlobalControlCallback;
}

void BehaviorRuntime::ClearGlobalControlCallback() {
  g_active_runtime = nullptr;
  mjcb_control = nullptr;
}

}  // namespace mujoco::plugin::behavior

