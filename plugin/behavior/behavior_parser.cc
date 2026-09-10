#include "behavior_parser.h"

#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "behavior_types.h"
#include <tinyxml2.h>

namespace mujoco::plugin::behavior {

std::vector<BehaviorDefinition> BehaviorParser::ParseXmlString(std::string_view xml_string) {
  tinyxml2::XMLDocument doc;
  if (doc.Parse(xml_string.data(), xml_string.size()) != tinyxml2::XML_SUCCESS) {
    std::cerr << "BehaviorParser: Failed to parse XML string: " << doc.ErrorStr() << "\n";
    return {};
  }
  return ParseXmlDocument(doc);
}

std::vector<BehaviorDefinition> BehaviorParser::ParseXmlDocument(const tinyxml2::XMLDocument& doc) {
  std::vector<BehaviorDefinition> behaviors;
  const tinyxml2::XMLElement* root = doc.RootElement();
  if (!root) return behaviors;

  // Search for top-level <behavior> or <behavior> inside <mujoco>, <custom>, or <extension>
  auto search_element = [&](const tinyxml2::XMLElement* parent, auto& self) -> void {
    for (const tinyxml2::XMLElement* child = parent->FirstChildElement();
         child != nullptr;
         child = child->NextSiblingElement()) {
      std::string tag = child->Value();
      if (tag == "behavior") {
        behaviors.push_back(ParseBehaviorElement(child));
      } else if (tag == "mujoco" || tag == "custom" || tag == "extension") {
        self(child, self);
      }
    }
  };

  if (std::string(root->Value()) == "behavior") {
    behaviors.push_back(ParseBehaviorElement(root));
  } else {
    search_element(root, search_element);
  }

  return behaviors;
}

bool BehaviorParser::ExtractAndStripBehaviors(std::string_view xml_string,
                                              std::string* clean_xml_out,
                                              std::vector<BehaviorDefinition>* behaviors_out) {
  tinyxml2::XMLDocument doc;
  if (doc.Parse(xml_string.data(), xml_string.size()) != tinyxml2::XML_SUCCESS) {
    return false;
  }

  if (behaviors_out) {
    *behaviors_out = ParseXmlDocument(doc);
  }

  std::vector<tinyxml2::XMLElement*> to_remove;
  auto find_behavior = [&](const tinyxml2::XMLElement* parent, auto& self) -> void {
    for (const tinyxml2::XMLElement* child = parent->FirstChildElement();
         child != nullptr;
         child = child->NextSiblingElement()) {
      if (std::string(child->Value()) == "behavior") {
        to_remove.push_back(const_cast<tinyxml2::XMLElement*>(child));
      } else {
        self(child, self);
      }
    }
  };

  const tinyxml2::XMLElement* root = doc.RootElement();
  if (root) {
    if (std::string(root->Value()) == "behavior") {
      to_remove.push_back(const_cast<tinyxml2::XMLElement*>(root));
    } else {
      find_behavior(root, find_behavior);
    }
  }

  for (auto* elem : to_remove) {
    if (elem->Parent()) {
      elem->Parent()->DeleteChild(elem);
    }
  }

  if (clean_xml_out) {
    tinyxml2::XMLPrinter printer;
    doc.Print(&printer);
    *clean_xml_out = printer.CStr();
  }

  return true;
}

BehaviorDefinition BehaviorParser::ParseBehaviorElement(const tinyxml2::XMLElement* elem) {
  BehaviorDefinition def;
  const char* name_attr = elem->Attribute("name");
  if (name_attr) {
    def.name = name_attr;
  } else {
    def.name = "default_behavior";
  }

  def.step_skip = elem->IntAttribute("step_skip", 1);
  if (elem->Attribute("every")) {
    def.step_skip = elem->IntAttribute("every");
  }
  def.period = elem->DoubleAttribute("period", 0.0);

  for (const tinyxml2::XMLElement* child = elem->FirstChildElement();
       child != nullptr;
       child = child->NextSiblingElement()) {
    std::string tag = child->Value();

    if (tag == "var") {
      const char* var_name = child->Attribute("name");
      double default_val = child->DoubleAttribute("default", 0.0);
      if (var_name) {
        def.default_vars[var_name] = default_val;
      }
    } else if (tag == "if") {
      auto if_stmt = ParseIfElement(child);
      if (if_stmt) def.statements.push_back(std::move(if_stmt));
    } else if (tag == "while") {
      auto while_stmt = ParseWhileElement(child);
      if (while_stmt) def.statements.push_back(std::move(while_stmt));
    } else if (tag == "for") {
      auto for_stmt = ParseForElement(child);
      if (for_stmt) def.statements.push_back(std::move(for_stmt));
    } else if (tag == "set" || tag == "action") {
      def.statements.push_back(std::make_unique<SetStatement>(ParseActionElement(child)));
    }
  }

  return def;
}

std::unique_ptr<ConditionNode> BehaviorParser::ParseConditionElement(const tinyxml2::XMLElement* elem) {
  if (!elem) return nullptr;
  std::string tag = elem->Value();

  auto node = std::make_unique<ConditionNode>();
  node->step_skip = elem->IntAttribute("step_skip", 1);
  if (elem->Attribute("every")) {
    node->step_skip = elem->IntAttribute("every");
  }
  node->period = elem->DoubleAttribute("period", 0.0);

  if (tag == "and") {
    node->logic_type = LogicType::kAnd;
    for (const tinyxml2::XMLElement* child = elem->FirstChildElement();
         child != nullptr;
         child = child->NextSiblingElement()) {
      auto child_cond = ParseConditionElement(child);
      if (child_cond) node->children.push_back(std::move(child_cond));
    }
    return node;
  }

  if (tag == "or") {
    node->logic_type = LogicType::kOr;
    for (const tinyxml2::XMLElement* child = elem->FirstChildElement();
         child != nullptr;
         child = child->NextSiblingElement()) {
      auto child_cond = ParseConditionElement(child);
      if (child_cond) node->children.push_back(std::move(child_cond));
    }
    return node;
  }

  if (tag == "not") {
    node->logic_type = LogicType::kNot;
    for (const tinyxml2::XMLElement* child = elem->FirstChildElement();
         child != nullptr;
         child = child->NextSiblingElement()) {
      auto child_cond = ParseConditionElement(child);
      if (child_cond) node->children.push_back(std::move(child_cond));
    }
    return node;
  }

  // Single condition element (<condition ...>)
  node->logic_type = LogicType::kCondition;
  const char* type_str = elem->Attribute("type");
  const char* name_str = elem->Attribute("name");
  const char* field_str = elem->Attribute("field");
  const char* op_str = elem->Attribute("op");
  const char* val_str = elem->Attribute("value");

  if (type_str) node->target_type = ParseTargetType(type_str);
  if (name_str) node->name = name_str;
  if (field_str) node->field = field_str;
  node->index = elem->IntAttribute("index", 0);
  if (op_str) node->op = ParseConditionOp(op_str);
  if (val_str) node->values = ParseDoubleVector(val_str);

  return node;
}

ActionNode BehaviorParser::ParseActionElement(const tinyxml2::XMLElement* elem) {
  ActionNode act;
  const char* type_str = elem->Attribute("type");
  const char* name_str = elem->Attribute("name");
  const char* field_str = elem->Attribute("field");
  const char* op_str = elem->Attribute("op");
  const char* val_str = elem->Attribute("value");

  if (type_str) act.target_type = ParseTargetType(type_str);
  if (name_str) act.name = name_str;
  if (field_str) act.field = field_str;
  act.index = elem->IntAttribute("index", -1);
  if (op_str) act.op = ParseActionOp(op_str);
  if (val_str) act.values = ParseDoubleVector(val_str);

  return act;
}

std::vector<ActionNode> BehaviorParser::ParseActionList(const tinyxml2::XMLElement* parent_elem) {
  std::vector<ActionNode> actions;
  if (!parent_elem) return actions;

  for (const tinyxml2::XMLElement* child = parent_elem->FirstChildElement();
       child != nullptr;
       child = child->NextSiblingElement()) {
    std::string tag = child->Value();
    if (tag == "set" || tag == "action") {
      actions.push_back(ParseActionElement(child));
    }
  }
  return actions;
}

std::unique_ptr<StatementNode> BehaviorParser::ParseIfElement(const tinyxml2::XMLElement* elem) {
  std::unique_ptr<ConditionNode> if_cond = nullptr;
  std::vector<ActionNode> then_actions;
  std::vector<IfBranch> elif_branches;
  std::vector<ActionNode> else_actions;

  int step_skip = elem->IntAttribute("step_skip", 1);
  if (elem->Attribute("every")) {
    step_skip = elem->IntAttribute("every");
  }
  double period = elem->DoubleAttribute("period", 0.0);

  for (const tinyxml2::XMLElement* child = elem->FirstChildElement();
       child != nullptr;
       child = child->NextSiblingElement()) {
    std::string tag = child->Value();
    if (tag == "condition" || tag == "and" || tag == "or" || tag == "not") {
      if_cond = ParseConditionElement(child);
    } else if (tag == "then") {
      then_actions = ParseActionList(child);
    } else if (tag == "elif") {
      IfBranch branch;
      for (const tinyxml2::XMLElement* elif_child = child->FirstChildElement();
           elif_child != nullptr;
           elif_child = elif_child->NextSiblingElement()) {
        std::string elif_tag = elif_child->Value();
        if (elif_tag == "condition" || elif_tag == "and" || elif_tag == "or" || elif_tag == "not") {
          branch.condition = ParseConditionElement(elif_child);
        } else if (elif_tag == "then") {
          branch.actions = ParseActionList(elif_child);
        }
      }
      if (branch.condition) {
        elif_branches.push_back(std::move(branch));
      }
    } else if (tag == "else") {
      else_actions = ParseActionList(child);
    }
  }

  // If decimation wasn't explicitly set on <if>, but was on the child condition, inherit it:
  if (step_skip <= 1 && period <= 0.0 && if_cond) {
    if (if_cond->step_skip > 1) {
      step_skip = if_cond->step_skip;
    }
    if (if_cond->period > 0.0) {
      period = if_cond->period;
    }
  }

  return std::make_unique<IfStatement>(std::move(if_cond), std::move(then_actions),
                                       std::move(elif_branches), std::move(else_actions),
                                       step_skip, period);
}

std::unique_ptr<StatementNode> BehaviorParser::ParseWhileElement(const tinyxml2::XMLElement* elem) {
  std::unique_ptr<ConditionNode> cond = nullptr;
  std::vector<ActionNode> actions;
  int max_iter = elem->IntAttribute("max_iterations", 1000);

  for (const tinyxml2::XMLElement* child = elem->FirstChildElement();
       child != nullptr;
       child = child->NextSiblingElement()) {
    std::string tag = child->Value();
    if (tag == "condition" || tag == "and" || tag == "or" || tag == "not") {
      cond = ParseConditionElement(child);
    } else if (tag == "do") {
      actions = ParseActionList(child);
    }
  }

  return std::make_unique<WhileStatement>(std::move(cond), std::move(actions), max_iter);
}

std::unique_ptr<StatementNode> BehaviorParser::ParseForElement(const tinyxml2::XMLElement* elem) {
  std::string var_name = elem->Attribute("var") ? elem->Attribute("var") : "i";
  double from = elem->DoubleAttribute("from", 0.0);
  double to = elem->DoubleAttribute("to", 1.0);
  double step = elem->DoubleAttribute("step", 1.0);
  std::vector<ActionNode> actions;

  for (const tinyxml2::XMLElement* child = elem->FirstChildElement();
       child != nullptr;
       child = child->NextSiblingElement()) {
    std::string tag = child->Value();
    if (tag == "do") {
      actions = ParseActionList(child);
    } else if (tag == "set" || tag == "action") {
      actions.push_back(ParseActionElement(child));
    }
  }

  return std::make_unique<ForStatement>(std::move(var_name), from, to, step, std::move(actions));
}

}  // namespace mujoco::plugin::behavior
