# Copyright 2026 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""PyStudio sample demonstrating live MJCF Behavior Blueprint execution.

Demonstrates Unreal Blueprint-style live visual debugging for declarative asset
behaviors. Displays live conditions, glowing active wires, transition logs,
and Level 1 bytecode disassembly.

Usage:
  python3 -m mujoco.experimental.studio.sample.behavior_demo
"""

import os
import sys

from absl import app as _app
from absl import flags as _flags
import mujoco
from mujoco.experimental.studio import behavior_inspector
from mujoco.experimental.studio import launch_passive
from mujoco.experimental.studio import messages
from mujoco.experimental.studio import parser
from mujoco.experimental.studio import step_control
from mujoco.experimental.studio import viewer_app
from mujoco.experimental.studio import viewer_protocol

vp = viewer_protocol

_MODEL = _flags.DEFINE_string(
    "model",
    None,
    "Optional path to model XML. If not specified, a rich interactive asset with behaviors is loaded.",
)
_GFX = _flags.DEFINE_enum(
    "gfx", None, vp.GFX_MODES, 'Graphics mode ("web" launches Web Viewer).'
)
_PORT = _flags.DEFINE_integer(
    "port", 0, "Web Viewer port (0 picks first free port >= 8080)."
)
_WIDTH = _flags.DEFINE_integer("width", 1400, "Width of the output window.")
_HEIGHT = _flags.DEFINE_integer("height", 900, "Height of the output window.")

# Self-contained interactive smart asset with embedded behaviors
_DEFAULT_DEMO_XML = """
<mujoco model="smart_appliance_blueprint_demo">
  <extension>
    <plugin plugin="mujoco.behavior"/>
  </extension>

  <compiler angle="radian"/>

  <visual>
    <headlight diffuse="0.7 0.7 0.7" ambient="0.3 0.3 0.3" specular="0.2 0.2 0.2"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="140" elevation="-20"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.35 0.45 0.6" rgb2="0.05 0.08 0.12" width="512" height="3072"/>
    <texture name="countertop_grid" type="2d" builtin="checker" width="512" height="512" rgb1="0.22 0.24 0.26" rgb2="0.16 0.18 0.20"/>
    <material name="countertop_surface" texture="countertop_grid" texrepeat="6 6" reflectance="0.15" roughness="0.4"/>
    <material name="stainless_steel" rgba="0.82 0.85 0.88 1.0" reflectance="0.4" roughness="0.2"/>
    <material name="dark_chassis" rgba="0.15 0.16 0.18 1.0" reflectance="0.1" roughness="0.5"/>
    <material name="glass_tint" rgba="0.12 0.15 0.18 0.75" reflectance="0.5" roughness="0.1"/>
    <material name="dial_metal" rgba="0.75 0.78 0.82 1.0" reflectance="0.3" roughness="0.3"/>
  </asset>

  <worldbody>
    <light pos="0.8 -0.8 1.5" dir="-0.8 0.8 -1.2" directional="true" diffuse="0.8 0.8 0.8" specular="0.3 0.3 0.3" castshadow="true"/>
    <light pos="-0.5 0.8 1.2" dir="0.5 -0.8 -1.0" directional="true" diffuse="0.4 0.4 0.4" specular="0.1 0.1 0.1" castshadow="false"/>
    <geom name="kitchen_counter" type="plane" size="1.2 1.2 0.05" pos="0 0 0" material="countertop_surface"/>

    <!-- Appliance Housing Base -->
    <body name="housing" pos="0 0 0.22">
      <!-- Outer Main Chassis -->
      <geom name="chassis" type="box" size="0.26 0.19 0.16" material="dark_chassis"/>
      <geom name="front_bezel" type="box" size="0.262 0.01 0.162" pos="0 -0.185 0" material="stainless_steel"/>
      <geom name="cavity_interior" type="box" size="0.16 0.16 0.12" pos="0.06 0 0" rgba="0.25 0.25 0.28 1.0"/>

      <!-- Interior Oven Cavity Light -->
      <site name="interior_light" pos="0.06 -0.12 0.10" size="0.02" type="sphere" rgba="0.2 0.2 0.2 1.0"/>

      <!-- Digital Status Indicator LED -->
      <site name="status_led" pos="-0.19 -0.198 0.10" size="0.015" type="sphere" rgba="0.1 0.5 1.0 1.0"/>
      <!-- Warning Flasher LED -->
      <site name="warning_led" pos="-0.19 -0.198 0.06" size="0.012" type="sphere" rgba="0.2 0.2 0.2 1.0"/>

      <!-- Dial / Knob (Interactive Control) -->
      <body name="dial_knob" pos="-0.19 -0.205 -0.02">
        <joint name="knob_joint" type="hinge" axis="0 1 0" range="-1.57 1.57" damping="0.05"/>
        <geom name="knob_geom" type="cylinder" size="0.032 0.015" zaxis="0 1 0" material="dial_metal"/>
        <geom name="knob_pointer" type="box" size="0.003 0.016 0.022" pos="0 0 0.012" rgba="1.0 0.2 0.2 1.0"/>
      </body>

      <!-- Push Button (Interactive Control) -->
      <body name="push_button" pos="-0.19 -0.202 -0.09">
        <joint name="button_joint" type="slide" axis="0 1 0" range="0 0.015" damping="0.1" stiffness="50"/>
        <geom name="button_geom" type="cylinder" size="0.022 0.01" zaxis="0 1 0" rgba="0.85 0.25 0.25 1.0"/>
      </body>

      <!-- Motorized Appliance Glass Door -->
      <body name="door" pos="0.21 -0.198 0">
        <joint name="door_hinge" type="hinge" axis="0 0 1" range="0 1.57" damping="0.3"/>
        <geom name="door_frame" type="box" size="0.15 0.008 0.14" pos="-0.15 0 0" material="stainless_steel"/>
        <geom name="door_glass" type="box" size="0.12 0.009 0.11" pos="-0.15 0 0" material="glass_tint"/>
        <geom name="door_handle" type="cylinder" size="0.008 0.07" pos="-0.27 -0.03 0" material="dial_metal"/>
      </body>
    </body>
  </worldbody>

  <actuator>
    <!-- Servomotor driving door position -->
    <position name="door_servo" joint="door_hinge" kp="80" ctrlrange="0 1.57"/>
  </actuator>

  <!-- ===================================================================== -->
  <!-- Behavior 1: Knob controls motorized door & LED indicator              -->
  <!-- ===================================================================== -->
  <behavior name="knob_controlled_door">
    <var name="cycle_count" default="0"/>
    <if>
      <!-- Trigger when knob is turned past 0.25 rad -->
      <condition type="joint" name="knob_joint" field="qpos" op="out_range" value="-0.25 0.25"/>
      <then>
        <!-- Command door to open (1.4 rad ~ 80 deg) -->
        <set type="actuator" name="door_servo" field="ctrl" value="1.4"/>
        <!-- Turn Status LED Green -->
        <set type="site" name="status_led" field="rgba" value="0.1 1.0 0.3 1.0"/>
        <!-- Turn Interior Cavity Lamp ON (Warm Glow) -->
        <set type="site" name="interior_light" field="rgba" value="1.0 0.85 0.3 1.0"/>
      </then>
      <else>
        <!-- Command door to close (0.0 rad) -->
        <set type="actuator" name="door_servo" field="ctrl" value="0.0"/>
        <!-- Turn Status LED Blue (Standby) -->
        <set type="site" name="status_led" field="rgba" value="0.1 0.5 1.0 1.0"/>
        <!-- Turn Interior Cavity Lamp OFF -->
        <set type="site" name="interior_light" field="rgba" value="0.2 0.2 0.2 1.0"/>
      </else>
    </if>
  </behavior>

  <!-- ===================================================================== -->
  <!-- Behavior 2: Push button activates safety warning flasher               -->
  <!-- ===================================================================== -->
  <behavior name="push_button_safety_alert">
    <if>
      <!-- Trigger when button is pressed inward > 0.005 m -->
      <condition type="joint" name="button_joint" field="qpos" op="gt" value="0.005"/>
      <then>
        <!-- Flash Warning LED bright amber/red -->
        <set type="site" name="warning_led" field="rgba" value="1.0 0.2 0.0 1.0"/>
      </then>
      <else>
        <!-- Extinguish Warning LED -->
        <set type="site" name="warning_led" field="rgba" value="0.15 0.15 0.15 1.0"/>
      </else>
    </if>
  </behavior>
</mujoco>
"""

_SHOWCASE_CANDIDATE = os.path.join(
    os.path.dirname(__file__), "behavior_showcase.xml"
)


def main(argv: list[str]) -> None:
  model_path = _MODEL.value or (
      argv[1] if len(argv) > 1 and not argv[1].startswith("--") else None
  )

  # Auto-discover realistic behavior showcase asset if no custom model path was given
  if not model_path:
    if os.path.exists(_SHOWCASE_CANDIDATE):
      model_path = _SHOWCASE_CANDIDATE

  if model_path:
    print(f"\n[ASSET LOADER] Loading model from: {model_path}")
    data = parser.parse(model_path)
    if not data:
      print(f"Failed to load model from {model_path}")
      sys.exit(1)
    model = data.model
  else:
    print("\n[ASSET LOADER] Loading built-in Smart Appliance Behavior Demo...")
    spec = mujoco.MjSpec.from_string(_DEFAULT_DEMO_XML)
    model = spec.compile()
    data = mujoco.MjData(model)

  title = "MuJoCo PyStudio - Behavior Blueprint Live Inspector"

  config = vp.ViewerConfig(
      title=title,
      width=_WIDTH.value,
      height=_HEIGHT.value,
      gfx=_GFX.value or "",
      http_port=_PORT.value,
  )

  print("\n" + "=" * 76)
  print(" MuJoCo Behavior Blueprint & Live Execution Inspector")
  print("=" * 76)
  print(f" Loaded Model: {model_path or 'Built-in Smart Appliance'}")
  print(" 3D Viewport Interaction:")
  print("   - Double-left-click or drag on dials/knobs or push-button to actuate.")
  print(" Behavior Blueprint Inspector Panel:")
  print("   - Live execution wires illuminate in green when conditions pass.")
  print("   - Dynamic readouts display live hardware state vs thresholds.")
  print("   - State transitions are recorded in real-time in 'Transition Log'.")
  print("   - Flat Level 1 Bytecode VM disassembly table shown in 'Level 1 Bytecode'.")
  print("=" * 76 + "\n")

  inspector = behavior_inspector.BehaviorInspector()
  inspector.on_model(messages.ModelEvent(model=model, path=model_path or ""))

  with launch_passive.launch_passive(
      config,
      viewer_plugins=[
          viewer_app.ViewerApp(),
          inspector,
      ],
      sim_plugins=[
          step_control.StepControl(),
      ],
  ) as handle:
    handle.send_to_viewer(
        messages.ModelEvent(model=model, path=model_path or "")
    )

    try:
      while handle.is_running():
        model, data = handle.sync(model, data)
    except KeyboardInterrupt:
      print("\nShutting down demo.", flush=True)


if __name__ == "__main__":
  _app.run(main)
