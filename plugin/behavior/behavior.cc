#include "behavior.h"

#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <mujoco/mjplugin.h>
#include <mujoco/mujoco.h>
#include "behavior_parser.h"
#include "behavior_runtime.h"

namespace mujoco::plugin::behavior {
namespace {

constexpr char kAttrXml[] = "xml";
constexpr char kAttrRules[] = "rules";

int PluginInit(const mjModel* m, mjData* d, int instance) {
  const char* xml_config = mj_getPluginConfig(m, instance, kAttrXml);
  if (!xml_config || xml_config[0] == '\0') {
    xml_config = mj_getPluginConfig(m, instance, kAttrRules);
  }

  auto runtime = std::make_unique<BehaviorRuntime>();
  if (xml_config && xml_config[0] != '\0') {
    runtime->LoadFromXmlString(xml_config);
  }
  runtime->Bind(m, d);

  d->plugin_data[instance] = reinterpret_cast<uintptr_t>(runtime.release());
  return 0;
}

void PluginDestroy(mjData* d, int instance) {
  delete reinterpret_cast<BehaviorRuntime*>(d->plugin_data[instance]);
  d->plugin_data[instance] = 0;
}

void PluginReset(const mjModel* m, mjtNum* plugin_state, void* plugin_data, int instance) {
  // Stateless or reset local state
}

void PluginCompute(const mjModel* m, mjData* d, int instance, int capability_bit) {
  auto* runtime = reinterpret_cast<BehaviorRuntime*>(d->plugin_data[instance]);
  if (runtime) {
    runtime->Step(m, d);
  }
}

}  // namespace

void BehaviorPlugin::RegisterPlugin() {
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = "mujoco.behavior";
  plugin.capabilityflags = mjPLUGIN_PASSIVE;

  static const char* const kAttributes[] = {kAttrXml, kAttrRules};
  plugin.nattribute = 2;
  plugin.attributes = kAttributes;

  plugin.nstate = [](const mjModel* m, int instance) { return 0; };
  plugin.init = PluginInit;
  plugin.destroy = PluginDestroy;
  plugin.reset = PluginReset;
  plugin.compute = PluginCompute;

  mjp_registerPlugin(&plugin);
}

}  // namespace mujoco::plugin::behavior
