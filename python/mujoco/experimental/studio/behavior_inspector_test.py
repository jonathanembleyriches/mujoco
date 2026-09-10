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
"""Tests for BehaviorInspector PyStudio plugin."""

import os
from absl.testing import absltest
import mujoco
from mujoco.experimental.studio import behavior_inspector
from mujoco.experimental.studio import messages

_TEST_XML = """
<mujoco model="behavior_inspector_test">
  <worldbody>
    <body name="body1" pos="0 0 0">
      <joint name="dial" type="hinge" axis="0 0 1"/>
      <geom name="geom1" type="sphere" size="0.1" rgba="0.1 0.1 0.1 1.0"/>
    </body>
    <body name="body2" pos="1 0 0">
      <joint name="door" type="hinge" axis="0 0 1"/>
      <geom name="door_geom" type="box" size="0.1 0.1 0.1"/>
    </body>
  </worldbody>
  <actuator>
    <position name="door_motor" joint="door" kp="50"/>
  </actuator>
  <behavior name="test_oven">
    <var name="counter" default="42.0"/>
    <if>
      <or>
        <condition type="joint" name="dial" field="qpos" op="gt" value="0.5"/>
        <condition type="var" name="counter" op="ge" value="100.0"/>
      </or>
      <then>
        <set type="actuator" name="door_motor" field="ctrl" value="1.57"/>
      </then>
      <else>
        <set type="actuator" name="door_motor" field="ctrl" value="0.0"/>
      </else>
    </if>
  </behavior>
</mujoco>
"""


class BehaviorInspectorTest(absltest.TestCase):

  def setUp(self):
    super().setUp()
    self.inspector = behavior_inspector.BehaviorInspector()
    spec = mujoco.MjSpec.from_string(_TEST_XML)
    self.model = spec.compile()
    self.data = mujoco.MjData(self.model)

  def test_parse_behavior_from_xml(self):
    self.inspector._load_from_xml_string(_TEST_XML)
    self.assertLen(self.inspector._behaviors, 1)

    behavior = self.inspector._behaviors[0]
    self.assertEqual(behavior.name, "test_oven")
    self.assertEqual(behavior.default_vars.get("counter"), 42.0)
    self.assertLen(behavior.statements, 1)

    stmt = behavior.statements[0]
    self.assertIsInstance(stmt, behavior_inspector.IfStatement)
    self.assertIsNotNone(stmt.if_condition)
    self.assertEqual(stmt.if_condition.logic_type, behavior_inspector.LogicType.OR)
    self.assertLen(stmt.if_condition.children, 2)
    self.assertLen(stmt.then_actions, 1)
    self.assertLen(stmt.else_actions, 1)

  def test_condition_evaluation_and_wire_highlighting(self):
    self.inspector._load_from_xml_string(_TEST_XML)
    self.inspector._vars.update(self.inspector._behaviors[0].default_vars)

    stmt = self.inspector._behaviors[0].statements[0]
    self.assertIsInstance(stmt, behavior_inspector.IfStatement)

    # Initial state: dial qpos = 0.0, counter = 42.0 -> Condition should evaluate to FALSE
    passed, desc, children = self.inspector._evaluate_condition(
        stmt.if_condition, self.model, self.data
    )
    self.assertFalse(passed)
    self.assertLen(children, 2)
    self.assertFalse(children[0][0])
    self.assertFalse(children[1][0])

    # Turn dial past threshold (0.7 > 0.5) -> Condition should evaluate to TRUE
    self.data.qpos[0] = 0.7
    passed, desc, children = self.inspector._evaluate_condition(
        stmt.if_condition, self.model, self.data
    )
    self.assertTrue(passed)
    self.assertTrue(children[0][0])  # Dial condition passed!
    self.assertFalse(children[1][0])  # Counter still < 100

  def test_bytecode_compilation(self):
    self.inspector._load_from_xml_string(_TEST_XML)
    self.inspector._compile_bytecode()

    self.assertNotEmpty(self.inspector._bytecode)
    # Check that bytecode contains conditional jumps and actions
    opcodes = [instr.op for instr in self.inspector._bytecode]
    self.assertIn(behavior_inspector.BytecodeOp.JMP_IF_FALSE, opcodes)
    self.assertIn(behavior_inspector.BytecodeOp.ACTION, opcodes)
    self.assertIn(behavior_inspector.BytecodeOp.JMP, opcodes)

  def test_transition_event_logging(self):
    self.inspector._load_from_xml_string(_TEST_XML)
    self.inspector._vars.update(self.inspector._behaviors[0].default_vars)

    # First evaluate with False
    self.inspector._update_branch_transition("test_oven", 0, False, "dial < 0.5", 1.0)
    self.assertEqual(self.inspector._prev_branch_states["test_oven_0"], "ELSE")

    # Now transition to True
    self.inspector._update_branch_transition("test_oven", 0, True, "dial > 0.5", 2.5)
    self.assertEqual(self.inspector._prev_branch_states["test_oven_0"], "THEN")

    # Verify transition log entry
    self.assertLen(self.inspector._transition_log, 1)
    event = self.inspector._transition_log[0]
    self.assertEqual(event.old_state, "ELSE")
    self.assertEqual(event.new_state, "THEN")
    self.assertAlmostEqual(event.sim_time, 2.5)

  def test_load_showcase_scene(self):
    scene_path = os.path.join(
        os.path.dirname(__file__), "sample", "behavior_showcase.xml"
    )
    if not os.path.exists(scene_path):
      return
    spec = mujoco.MjSpec.from_file(scene_path)
    model = spec.compile()
    self.assertIsNotNone(model)
    self.inspector.on_model(messages.ModelEvent(model=model, path=scene_path))
    self.assertNotEmpty(self.inspector._behaviors)

    # Test physical actuation without qpos overwriting
    data = mujoco.MjData(model)
    btn_id = mujoco.mj_name2id(
        model, int(mujoco.mjtObj.mjOBJ_JOINT), "portal_button_joint"
    )
    door_id = mujoco.mj_name2id(
        model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), "blast_door_motor"
    )
    cap_id = mujoco.mj_name2id(
        model, int(mujoco.mjtObj.mjOBJ_GEOM), "portal_button_cap"
    )
    self.assertGreaterEqual(btn_id, 0)
    self.assertGreaterEqual(door_id, 0)
    self.assertGreaterEqual(cap_id, 0)

    # 1. Unpressed state: door motor is 0.0
    self.inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[door_id], 0.0)

    # 2. Press button past threshold (< -0.012 m): door motor opens, cap glows
    btn_adr = model.jnt_qposadr[btn_id]
    data.qpos[btn_adr] = -0.02
    self.inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[door_id], 0.75)
    self.assertAlmostEqual(model.geom_rgba[cap_id, 0], 0.1)
    self.assertAlmostEqual(model.geom_rgba[cap_id, 1], 1.0)

  def test_include_tag_resolution(self):
    import tempfile
    with tempfile.TemporaryDirectory() as tmpdir:
      child_xml = os.path.join(tmpdir, "child.xml")
      with open(child_xml, "w") as f:
        f.write("""<mujoco>
          <behavior name="child_behavior">
            <set type="actuator" name="test" field="ctrl" value="1.0"/>
          </behavior>
        </mujoco>""")

      parent_xml = os.path.join(tmpdir, "parent.xml")
      with open(parent_xml, "w") as f:
        f.write(f"""<mujoco>
          <include file="child.xml"/>
        </mujoco>""")

      insp = behavior_inspector.BehaviorInspector()
      insp.on_model(messages.ModelEvent(model=self.model, path=parent_xml))
      self.assertNotEmpty(insp._behaviors)
      self.assertEqual(insp._behaviors[0].name, "child_behavior")

  def test_step_executes_actuator_ctrl_without_overwriting_qpos(self):
    self.inspector._load_from_xml_string(_TEST_XML)
    self.inspector._vars.update(self.inspector._behaviors[0].default_vars)

    act_id = mujoco.mj_name2id(
        self.model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), "door_motor"
    )
    self.assertGreaterEqual(act_id, 0)

    # Initial condition: dial=0.0 <= 0.5, counter=42 < 100 -> Condition is FALSE
    self.data.ctrl[act_id] = 99.0
    initial_qpos_dial = float(self.data.qpos[0])
    initial_qpos_door = float(self.data.qpos[1])

    self.inspector.step(self.model, self.data)

    # ELSE action sets door_motor ctrl to 0.0
    self.assertAlmostEqual(self.data.ctrl[act_id], 0.0)
    # Verify qpos is NOT hard-set by behaviors:
    self.assertAlmostEqual(self.data.qpos[0], initial_qpos_dial)
    self.assertAlmostEqual(self.data.qpos[1], initial_qpos_door)

    # Now turn dial past threshold (0.8 > 0.5) -> Condition evaluates to TRUE
    self.data.qpos[0] = 0.8
    self.inspector.step(self.model, self.data)

    # THEN action sets door_motor ctrl to 1.57
    self.assertAlmostEqual(self.data.ctrl[act_id], 1.57)
    # Verify qpos is NOT overwritten:
    self.assertAlmostEqual(self.data.qpos[0], 0.8)
    self.assertAlmostEqual(self.data.qpos[1], initial_qpos_door)

  def test_step_visual_properties_and_vars(self):
    xml_visual = """
    <mujoco model="visual_test">
      <worldbody>
        <geom name="box1" type="box" size="0.1 0.1 0.1" rgba="0.1 0.1 0.1 1.0"/>
        <site name="led1" pos="0 0 0" size="0.01" rgba="0.0 0.0 0.0 1.0"/>
      </worldbody>
      <behavior name="visual_behavior">
        <var name="lamp_power" default="0.0"/>
        <set type="geom" name="box1" field="rgba" value="1.0 0.5 0.2 1.0"/>
        <set type="site" name="led1" field="rgba" value="0.0 1.0 0.0 1.0"/>
        <set type="var" name="lamp_power" value="75.0"/>
      </behavior>
    </mujoco>
    """
    spec = mujoco.MjSpec.from_string(xml_visual)
    model = spec.compile()
    data = mujoco.MjData(model)

    inspector = behavior_inspector.BehaviorInspector()
    inspector._load_from_xml_string(xml_visual)

    gid = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_GEOM), "box1")
    sid = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_SITE), "led1")

    inspector.step(model, data)

    # Verify geom rgba was updated
    self.assertAlmostEqual(model.geom_rgba[gid, 0], 1.0)
    self.assertAlmostEqual(model.geom_rgba[gid, 1], 0.5)
    self.assertAlmostEqual(model.geom_rgba[gid, 2], 0.2)
    self.assertAlmostEqual(model.geom_rgba[gid, 3], 1.0)

    # Verify site rgba was updated
    self.assertAlmostEqual(model.site_rgba[sid, 0], 0.0)
    self.assertAlmostEqual(model.site_rgba[sid, 1], 1.0)
    self.assertAlmostEqual(model.site_rgba[sid, 2], 0.0)

    # Verify var was updated
    self.assertEqual(inspector._vars.get("lamp_power"), 75.0)

  def test_collect_leaf_conditions(self):
    self.inspector._load_from_xml_string(_TEST_XML)
    stmt = self.inspector._behaviors[0].statements[0]
    self.assertIsInstance(stmt, behavior_inspector.IfStatement)

    leaf_conds = self.inspector._collect_leaf_conditions(stmt.if_condition)
    self.assertLen(leaf_conds, 2)
    self.assertEqual(leaf_conds[0].name, "dial")
    self.assertEqual(leaf_conds[1].name, "counter")

  def test_execute_action_actuator_ops(self):
    act_set = behavior_inspector.ActionNode(
        target_type=behavior_inspector.TargetType.ACTUATOR,
        name="door_motor",
        field="ctrl",
        op=behavior_inspector.ActionOp.SET,
        values=[2.0],
    )
    act_add = behavior_inspector.ActionNode(
        target_type=behavior_inspector.TargetType.ACTUATOR,
        name="door_motor",
        field="ctrl",
        op=behavior_inspector.ActionOp.ADD,
        values=[0.5],
    )
    act_scale = behavior_inspector.ActionNode(
        target_type=behavior_inspector.TargetType.ACTUATOR,
        name="door_motor",
        field="ctrl",
        op=behavior_inspector.ActionOp.SCALE,
        values=[2.0],
    )
    act_clamp = behavior_inspector.ActionNode(
        target_type=behavior_inspector.TargetType.ACTUATOR,
        name="door_motor",
        field="ctrl",
        op=behavior_inspector.ActionOp.CLAMP,
        values=[0.0, 3.0],
    )

    act_id = mujoco.mj_name2id(
        self.model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), "door_motor"
    )

    self.inspector._execute_action(act_set, self.model, self.data)
    self.assertAlmostEqual(self.data.ctrl[act_id], 2.0)

    self.inspector._execute_action(act_add, self.model, self.data)
    self.assertAlmostEqual(self.data.ctrl[act_id], 2.5)

    self.inspector._execute_action(act_scale, self.model, self.data)
    self.assertAlmostEqual(self.data.ctrl[act_id], 5.0)

    self.inspector._execute_action(act_clamp, self.model, self.data)
    self.assertAlmostEqual(self.data.ctrl[act_id], 3.0)

  def test_appliance_physics_cycle_and_rgba(self):
    appliance_xml = """
    <mujoco model="test_appliance">
      <worldbody>
        <body name="dial_body">
          <joint name="joint_dial_0" type="hinge" axis="0 0 1" range="-1.57 1.57"/>
          <geom name="dial_pointer_visual_0" type="cylinder" size="0.01 0.02" rgba="0.1 0.1 0.1 1.0"/>
        </body>
        <body name="door_body">
          <joint name="door_hinge" type="hinge" axis="0 1 0" range="0 1.57"/>
          <geom name="door_geom" type="box" size="0.2 0.02 0.15"/>
        </body>
      </worldbody>
      <actuator>
        <position name="door_motor" joint="door_hinge" kp="100"/>
      </actuator>
      <behavior name="appliance_door_control">
        <if>
          <condition type="joint" name="joint_dial_0" op="gt" value="0.15"/>
          <then>
            <set type="actuator" name="door_motor" field="ctrl" value="1.4"/>
            <set type="geom" name="dial_pointer_visual_0" field="rgba" value="1.0 0.3 0.0 1.0"/>
          </then>
          <else>
            <set type="actuator" name="door_motor" field="ctrl" value="0.0"/>
            <set type="geom" name="dial_pointer_visual_0" field="rgba" value="0.1 0.1 0.1 1.0"/>
          </else>
        </if>
      </behavior>
    </mujoco>
    """
    inspector = behavior_inspector.BehaviorInspector()
    inspector._load_from_xml_string(appliance_xml)

    spec = mujoco.MjSpec.from_string(appliance_xml)
    model = spec.compile()
    data = mujoco.MjData(model)

    act_id = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), "door_motor")
    gid_pointer = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_GEOM), "dial_pointer_visual_0")
    hinge_id = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), "door_hinge")
    dial_id = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), "joint_dial_0")
    door_qpos_idx = model.jnt_qposadr[hinge_id]
    dial_qpos_idx = model.jnt_qposadr[dial_id]

    # Initial state: dial is at 0.0 -> door ctrl is 0.0, pointer is dark gray
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[act_id], 0.0)
    self.assertAlmostEqual(model.geom_rgba[gid_pointer, 0], 0.1)

    # Phase 1: Rotate dial past 0.15 rad (e.g. 0.5 rad)
    data.qpos[dial_qpos_idx] = 0.5
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[act_id], 1.4)
    # Verify pointer RGBA changed to bright orange [1.0, 0.3, 0.0, 1.0]
    self.assertAlmostEqual(model.geom_rgba[gid_pointer, 0], 1.0)
    self.assertAlmostEqual(model.geom_rgba[gid_pointer, 1], 0.3)
    self.assertAlmostEqual(model.geom_rgba[gid_pointer, 2], 0.0)

    # Step physics to open door
    for _ in range(600):
      inspector.step(model, data)
      mujoco.mj_step(model, data)
    self.assertGreater(data.qpos[door_qpos_idx], 1.0)

    # Phase 2: Rotate dial back to 0.0
    data.qpos[dial_qpos_idx] = 0.0
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[act_id], 0.0)
    # Verify pointer RGBA changed back to dark gray [0.1, 0.1, 0.1, 1.0]
    self.assertAlmostEqual(model.geom_rgba[gid_pointer, 0], 0.1)
    self.assertAlmostEqual(model.geom_rgba[gid_pointer, 1], 0.1)
    self.assertAlmostEqual(model.geom_rgba[gid_pointer, 2], 0.1)

    # Step physics to close door: must not blow past 0 into negative trapped latch
    min_door_qpos = 100.0
    for _ in range(600):
      inspector.step(model, data)
      mujoco.mj_step(model, data)
      min_door_qpos = min(min_door_qpos, data.qpos[door_qpos_idx])
    # The door should land smoothly without excessive negative overshoot
    self.assertGreater(min_door_qpos, -0.05)
    self.assertLess(data.qpos[door_qpos_idx], 0.2)

    # Phase 3: Rotate dial to 0.5 again - door MUST reopen smoothly without being stuck
    data.qpos[dial_qpos_idx] = 0.5
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[act_id], 1.4)
    self.assertAlmostEqual(model.geom_rgba[gid_pointer, 0], 1.0)

    for _ in range(600):
      inspector.step(model, data)
      mujoco.mj_step(model, data)
    # Door reopened successfully past 1.0 rad!
    self.assertGreater(data.qpos[door_qpos_idx], 1.0)

  def test_behavior_showcase_asset(self):
    showcase_path = os.path.join(
        os.path.dirname(__file__), "sample", "behavior_showcase.xml"
    )
    self.assertTrue(os.path.isfile(showcase_path))
    with open(showcase_path, "r", encoding="utf-8") as f:
      xml_content = f.read()

    spec = mujoco.MjSpec.from_string(xml_content)
    model = spec.compile()
    data = mujoco.MjData(model)

    inspector = behavior_inspector.BehaviorInspector()
    inspector._load_from_xml_string(xml_content)
    self.assertGreaterEqual(len(inspector._behaviors), 7)

    # 1. Exhibit 1: Portal Pressure Button & Blast Door
    p_btn_jnt = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), "portal_button_joint")
    door_act = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), "blast_door_motor")
    p_btn_geom = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_GEOM), "portal_button_cap")
    p_node1_geom = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_GEOM), "cable_node_1")
    p_beacon_geom = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_GEOM), "door_beacon_1")

    # Initial state: unpressed
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[door_act], 0.0)
    self.assertAlmostEqual(model.geom_rgba[p_btn_geom, 0], 1.0)  # Orange/Red
    self.assertAlmostEqual(model.geom_rgba[p_beacon_geom, 0], 1.0)  # Red beacon

    # Depress button (qpos <= -0.015, e.g. -0.02)
    data.qpos[model.jnt_qposadr[p_btn_jnt]] = -0.02
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[door_act], 0.75)
    self.assertAlmostEqual(model.geom_rgba[p_btn_geom, 0], 0.05)  # Cyan
    self.assertAlmostEqual(model.geom_rgba[p_btn_geom, 1], 0.85)
    self.assertAlmostEqual(model.geom_rgba[p_node1_geom, 1], 0.85)  # Cable node cyan
    self.assertAlmostEqual(model.geom_rgba[p_beacon_geom, 1], 1.0)  # Green beacon

    # 2. Exhibit 2: Rotary Valve & Cargo Elevator
    valve_jnt = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), "valve_wheel_joint")
    elev_act = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), "elevator_motor")
    elev_beacon = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_SITE), "elevator_beacon")

    # Turn valve > 0.45 (e.g. 0.8)
    data.qpos[model.jnt_qposadr[valve_jnt]] = 0.8
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[elev_act], 0.60)
    self.assertAlmostEqual(model.site_rgba[elev_beacon, 1], 1.0)  # Green beacon

    # 3. Exhibit 3: Console Pushbutton & Vault Airlock
    c_btn_jnt = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), "console_button_joint")
    vault_act = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), "vault_hatch_motor")
    vault_light = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_SITE), "vault_interior_light")

    # Press button <= -0.008 (e.g. -0.015)
    data.qpos[model.jnt_qposadr[c_btn_jnt]] = -0.015
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[vault_act], 1.55)
    self.assertAlmostEqual(model.site_rgba[vault_light, 0], 1.0)  # Bright interior

    # 4. Exhibit 4: 3-Way Selector Lever (Reactor Core)
    sel_jnt = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), "selector_lever_joint")
    core_geom = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_GEOM), "reactor_core_sphere")

    # State OFF: lever < -0.25 (e.g. -0.5)
    data.qpos[model.jnt_qposadr[sel_jnt]] = -0.5
    inspector.step(model, data)
    self.assertAlmostEqual(model.geom_rgba[core_geom, 0], 0.12)

    # State NOMINAL: lever in [-0.25, 0.25] (e.g. 0.0)
    data.qpos[model.jnt_qposadr[sel_jnt]] = 0.0
    inspector.step(model, data)
    self.assertAlmostEqual(model.geom_rgba[core_geom, 0], 0.15)
    self.assertAlmostEqual(model.geom_rgba[core_geom, 1], 0.60)

    # State OVERDRIVE: lever > 0.25 (e.g. 0.6)
    data.qpos[model.jnt_qposadr[sel_jnt]] = 0.6
    inspector.step(model, data)
    self.assertAlmostEqual(model.geom_rgba[core_geom, 0], 1.0)
    self.assertAlmostEqual(model.geom_rgba[core_geom, 1], 0.35)

    # 5. Exhibit 5: Two-Man Rule Safety Interlock (Logical AND)
    key1_jnt = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), "key_switch_1_joint")
    key2_jnt = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), "key_switch_2_joint")
    shield_act = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), "shield_motor")
    artifact_geom = mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_GEOM), "gold_artifact_sphere")

    # Only Key 1 active: shield remains closed
    data.qpos[model.jnt_qposadr[key1_jnt]] = 0.8
    data.qpos[model.jnt_qposadr[key2_jnt]] = 0.0
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[shield_act], 0.0)
    self.assertAlmostEqual(model.geom_rgba[artifact_geom, 0], 0.4)

    # Both Key 1 and Key 2 active: shield lifts, artifact shines gold!
    data.qpos[model.jnt_qposadr[key2_jnt]] = 0.8
    inspector.step(model, data)
    self.assertAlmostEqual(data.ctrl[shield_act], 0.35)
    self.assertAlmostEqual(model.geom_rgba[artifact_geom, 0], 1.0)
    self.assertAlmostEqual(model.geom_rgba[artifact_geom, 1], 0.85)

  def test_behavior_and_if_decimation(self):
    xml = """
    <mujoco model="decim_py">
      <option timestep="0.002"/>
      <worldbody>
        <body name="b1" pos="0 0 0">
          <joint name="j1" type="hinge"/>
          <geom name="g1" type="sphere" size="0.1"/>
        </body>
        <body name="b2" pos="1 0 0">
          <joint name="j2" type="hinge"/>
          <geom name="g2" type="sphere" size="0.1"/>
        </body>
      </worldbody>
      <actuator>
        <position name="m1" joint="j1" kp="1"/>
        <position name="m2" joint="j2" kp="1"/>
      </actuator>
      <behavior name="b_every5" every="5">
        <set type="actuator" name="m1" op="add" value="1.0"/>
      </behavior>
      <behavior name="b_every3">
        <if every="3">
          <condition type="joint" name="j2" op="le" value="10.0"/>
          <then>
            <set type="actuator" name="m2" op="add" value="2.0"/>
          </then>
        </if>
      </behavior>
    </mujoco>
    """
    spec = mujoco.MjSpec.from_string(xml)
    model = spec.compile()
    data = mujoco.MjData(model)

    inspector = behavior_inspector.BehaviorInspector()
    inspector._load_from_xml_string(xml)

    self.assertEqual(inspector._behaviors[0].step_skip, 5)
    self.assertEqual(inspector._behaviors[1].statements[0].step_skip, 3)

    # Step 0: time = 0.0 -> both execute
    inspector.step(model, data)
    self.assertEqual(data.ctrl[0], 1.0)
    self.assertEqual(data.ctrl[1], 2.0)

    # Step 1: time = 0.002 -> neither executes
    data.time = 0.002
    inspector.step(model, data)
    self.assertEqual(data.ctrl[0], 1.0)
    self.assertEqual(data.ctrl[1], 2.0)

    # Step 2: time = 0.004 -> neither executes
    data.time = 0.004
    inspector.step(model, data)
    self.assertEqual(data.ctrl[0], 1.0)
    self.assertEqual(data.ctrl[1], 2.0)

    # Step 3: time = 0.006 -> every 3 executes (+2 -> 4.0), every 5 skipped
    data.time = 0.006
    inspector.step(model, data)
    self.assertEqual(data.ctrl[0], 1.0)
    self.assertEqual(data.ctrl[1], 4.0)

    # Step 4: time = 0.008 -> neither executes
    data.time = 0.008
    inspector.step(model, data)
    self.assertEqual(data.ctrl[0], 1.0)
    self.assertEqual(data.ctrl[1], 4.0)

    # Step 5: time = 0.010 -> every 5 executes (+1 -> 2.0), every 3 skipped
    data.time = 0.010
    inspector.step(model, data)
    self.assertEqual(data.ctrl[0], 2.0)
    self.assertEqual(data.ctrl[1], 4.0)


if __name__ == "__main__":
  absltest.main()

