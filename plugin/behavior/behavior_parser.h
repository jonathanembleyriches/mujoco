#ifndef THIRD_PARTY_MUJOCO_PLUGIN_BEHAVIOR_BEHAVIOR_PARSER_H_
#define THIRD_PARTY_MUJOCO_PLUGIN_BEHAVIOR_BEHAVIOR_PARSER_H_

#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "behavior_types.h"
#include <tinyxml2.h>

namespace mujoco::plugin::behavior {

class BehaviorParser {
 public:
  static std::vector<BehaviorDefinition> ParseXmlString(std::string_view xml_string);
  static std::vector<BehaviorDefinition> ParseXmlDocument(const tinyxml2::XMLDocument& doc);
  static BehaviorDefinition ParseBehaviorElement(const tinyxml2::XMLElement* elem);

  // Extracts <behavior> nodes and generates a valid, standard MJCF string for mj_parseXMLString
  static bool ExtractAndStripBehaviors(std::string_view xml_string,
                                       std::string* clean_xml_out,
                                       std::vector<BehaviorDefinition>* behaviors_out);

 private:
  static std::unique_ptr<ConditionNode> ParseConditionElement(const tinyxml2::XMLElement* elem);
  static ActionNode ParseActionElement(const tinyxml2::XMLElement* elem);
  static std::vector<ActionNode> ParseActionList(const tinyxml2::XMLElement* parent_elem);
  static std::unique_ptr<StatementNode> ParseIfElement(const tinyxml2::XMLElement* elem);
  static std::unique_ptr<StatementNode> ParseWhileElement(const tinyxml2::XMLElement* elem);
  static std::unique_ptr<StatementNode> ParseForElement(const tinyxml2::XMLElement* elem);
};

}  // namespace mujoco::plugin::behavior

#endif  // THIRD_PARTY_MUJOCO_PLUGIN_BEHAVIOR_BEHAVIOR_PARSER_H_
