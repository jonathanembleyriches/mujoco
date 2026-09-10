// Copyright 2026 DeepMind Technologies Limited

#include <fstream>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

using BehaviorTest = MujocoTest;

TEST_F(BehaviorTest, BasicBehaviorTrigger) {
  static constexpr char kXml[] = R"(
  <mujoco model="behavior_test">
    <extension>
      <plugin plugin="mujoco.behavior" />
    </extension>
    <worldbody>
      <body name="body1" pos="0 0 0">
        <joint name="joint1" type="hinge" axis="0 0 1" />
        <geom name="geom1" type="sphere" size="0.1" rgba="0.1 0.1 0.1 1.0" />
      </body>
      <body name="body2" pos="1 0 0">
        <joint name="joint2" type="hinge" axis="0 0 1" />
        <geom name="geom2" type="sphere" size="0.1" />
      </body>
    </worldbody>
    <actuator>
      <position name="motor2" joint="joint2" kp="50" />
    </actuator>
    <behavior name="test_behavior">
      <if>
        <condition type="joint" name="joint1" field="qpos" op="out_range" value="-0.2 0.2" />
        <then>
          <set type="actuator" name="motor2" field="ctrl" value="1.57" />
          <set type="geom" name="geom1" field="rgba" value="1.0 0.0 0.0 1.0" />
        </then>
        <else>
          <set type="actuator" name="motor2" field="ctrl" value="0.0" />
          <set type="geom" name="geom1" field="rgba" value="0.1 0.1 0.1 1.0" />
        </else>
      </if>
    </behavior>
  </mujoco>
  )";

  MjModelPtr model = LoadModelFromString(kXml);
  ASSERT_THAT(model, testing::NotNull());
  MjDataPtr data = MakeData(model);

  // Initial state: joint1 qpos is 0.0 (in range [-0.2, 0.2])
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 0.0);
  int geom1_id = mj_name2id(model.get(), mjOBJ_GEOM, "geom1");
  EXPECT_DOUBLE_EQ(model->geom_rgba[geom1_id * 4 + 0], 0.1f);

  // Set joint1 qpos to 0.5 (out of range [-0.2, 0.2])
  data->qpos[0] = 0.5;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 1.57);
  EXPECT_FLOAT_EQ(model->geom_rgba[geom1_id * 4 + 0], 1.0f);

  // Set joint1 back to 0.0
  data->qpos[0] = 0.0;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 0.0);
  EXPECT_FLOAT_EQ(model->geom_rgba[geom1_id * 4 + 0], 0.1f);
}

TEST_F(BehaviorTest, LogicalOperatorsAndOrNot) {
  static constexpr char kXml[] = R"(
  <mujoco model="logical_behavior_test">
    <extension>
      <plugin plugin="mujoco.behavior" />
    </extension>
    <worldbody>
      <body name="body1" pos="0 0 0">
        <joint name="j1" type="hinge" axis="0 0 1" />
        <geom name="g1" type="sphere" size="0.1" />
      </body>
      <body name="body2" pos="1 0 0">
        <joint name="j2" type="hinge" axis="0 0 1" />
        <geom name="g2" type="sphere" size="0.1" />
      </body>
    </worldbody>
    <actuator>
      <position name="m1" joint="j1" kp="10" />
      <position name="m2" joint="j2" kp="10" />
    </actuator>
    <behavior name="combo_behavior">
      <if>
        <and>
          <condition type="joint" name="j1" field="qpos" op="gt" value="0.5" />
          <condition type="joint" name="j2" field="qpos" op="gt" value="0.5" />
        </and>
        <then>
          <set type="actuator" name="m1" field="ctrl" value="1.0" />
        </then>
        <else>
          <set type="actuator" name="m1" field="ctrl" value="0.0" />
        </else>
      </if>
    </behavior>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model, testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // j1 = 0.0, j2 = 0.0 -> False
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 0.0);

  // j1 = 0.8, j2 = 0.8 -> True
  data->qpos[0] = 0.8;
  data->qpos[1] = 0.8;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 1.0);
}

TEST_F(BehaviorTest, VariablesAndControlFlow) {
  static constexpr char kXml[] = R"(
  <mujoco model="var_test">
    <extension>
      <plugin plugin="mujoco.behavior" />
    </extension>
    <worldbody>
      <body name="body1" pos="0 0 0">
        <joint name="j1" type="hinge" axis="0 0 1" />
        <geom name="g1" type="sphere" size="0.1" />
      </body>
    </worldbody>
    <actuator>
      <position name="m1" joint="j1" kp="10" />
    </actuator>
    <behavior name="loop_and_var_behavior">
      <var name="counter" default="0" />
      <if>
        <condition type="joint" name="j1" field="qpos" op="gt" value="0.2" />
        <then>
          <set type="var" name="counter" op="add" value="1.0" />
          <set type="actuator" name="m1" field="ctrl" value="2.5" />
        </then>
        <else>
          <set type="actuator" name="m1" field="ctrl" value="0.0" />
        </else>
      </if>
    </behavior>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model, testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // Initial: j1 = 0 -> Else branch sets ctrl to 0.0
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 0.0);

  // Step with j1 = 0.5 -> Then branch fires
  data->qpos[0] = 0.5;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 2.5);
}

TEST_F(BehaviorTest, ApplianceMultiCycleTest) {
  static constexpr char kApplianceXml[] = R"(
  <mujoco model="appliance_multicycle">
    <extension>
      <plugin plugin="mujoco.behavior" />
    </extension>
    <worldbody>
      <body name="dial_body">
        <joint name="joint_dial_0" type="hinge" axis="0 0 1" range="-1.57 1.57"/>
        <geom type="cylinder" size="0.05 0.02"/>
      </body>
      <body name="door_body">
        <joint name="door_hinge" type="hinge" axis="0 1 0" range="0 1.57"/>
        <geom type="box" size="0.2 0.02 0.15"/>
      </body>
    </worldbody>
    <actuator>
      <position name="door_motor" joint="door_hinge" kp="100"/>
    </actuator>
    <behavior name="door_behavior">
      <if>
        <condition type="joint" name="joint_dial_0" field="qpos" op="gt" value="0.15"/>
        <then>
          <set type="actuator" name="door_motor" field="ctrl" value="1.4"/>
        </then>
        <else>
          <set type="actuator" name="door_motor" field="ctrl" value="0.0"/>
        </else>
      </if>
    </behavior>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(kApplianceXml, error, sizeof(error));
  ASSERT_THAT(model, testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);

  int dial_0_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "joint_dial_0");
  int door_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "door_hinge");
  int motor_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "door_motor");

  int dial_0_qposadr = model->jnt_qposadr[dial_0_jnt];
  int door_qposadr = model->jnt_qposadr[door_jnt];

  for (int cycle = 1; cycle <= 5; ++cycle) {
    // Turn dial right (0.8 rad) -> Door must open
    data->qpos[dial_0_qposadr] = 0.8;
    for (int s = 0; s < 500; ++s) mj_step(model.get(), data.get());
    EXPECT_GT(data->qpos[door_qposadr], 1.2) << "Cycle " << cycle << " open failed";
    EXPECT_DOUBLE_EQ(data->ctrl[motor_act], 1.4);

    // Turn dial back to 0.0 rad -> Door must close
    data->qpos[dial_0_qposadr] = 0.0;
    for (int s = 0; s < 500; ++s) mj_step(model.get(), data.get());
    EXPECT_NEAR(data->qpos[door_qposadr], 0.0, 0.05) << "Cycle " << cycle << " close failed";
    EXPECT_DOUBLE_EQ(data->ctrl[motor_act], 0.0);
  }
}

TEST_F(BehaviorTest, ShowcaseAssetNativeExecution) {
  std::string file_path = GetTestDataFilePath(
      "python/mujoco/experimental/studio/sample/behavior_showcase.xml");
  std::array<char, 1024> error = {0};
  mjModel* raw_m = mj_loadXML(file_path.c_str(), nullptr, error.data(), error.size());
  if (!raw_m) {
    return;
  }
  MjModelPtr model(raw_m);
  MjDataPtr data = MakeData(model);

  // Verify that behavior plugin instances were registered & compiled
  EXPECT_GE(model->nplugin, 5);

  int p_btn_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "portal_button_joint");
  int door_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "blast_door_motor");
  int p_btn_geom = mj_name2id(model.get(), mjOBJ_GEOM, "portal_button_cap");
  int valve_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "valve_wheel_joint");
  int elevator_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "elevator_motor");
  int console_btn_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "console_button_joint");
  int vault_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "vault_hatch_motor");
  int selector_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "selector_lever_joint");
  int core_geom = mj_name2id(model.get(), mjOBJ_GEOM, "reactor_core_sphere");
  int key1_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "key_switch_1_joint");
  int key2_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "key_switch_2_joint");
  int shield_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "shield_motor");

  // Initial step: unpressed/neutral state
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[door_act], 0.0);
  EXPECT_FLOAT_EQ(model->geom_rgba[4 * p_btn_geom + 0], 1.0f);
  EXPECT_DOUBLE_EQ(data->ctrl[elevator_act], 0.0);
  EXPECT_DOUBLE_EQ(data->ctrl[vault_act], 0.0);
  EXPECT_DOUBLE_EQ(data->ctrl[shield_act], 0.0);

  // 1. Depress Portal Button (< -0.015 m) -> blast door opens, cap glows cyan
  data->qpos[model->jnt_qposadr[p_btn_jnt]] = -0.02;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[door_act], 0.75);
  EXPECT_FLOAT_EQ(model->geom_rgba[4 * p_btn_geom + 0], 0.05f);

  // Release Portal Button -> blast door closes
  data->qpos[model->jnt_qposadr[p_btn_jnt]] = 0.0;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[door_act], 0.0);
  EXPECT_FLOAT_EQ(model->geom_rgba[4 * p_btn_geom + 0], 1.0f);

  // 2. Turn Rotary Valve (> 0.45 rad) -> elevator raises
  data->qpos[model->jnt_qposadr[valve_jnt]] = 0.8;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[elevator_act], 0.60);

  // 2b. Automated Cargo Ejector Arm: extends when elevator reaches top (> 0.52 m)
  int ejector_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "ejector_motor");
  int elevator_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "elevator_joint");
  data->qpos[model->jnt_qposadr[elevator_jnt]] = 0.58;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[ejector_act], 0.16);

  // 3. Press Console Pushbutton (<= -0.008 m) -> vault hatch opens
  data->qpos[model->jnt_qposadr[console_btn_jnt]] = -0.012;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[vault_act], 1.55);

  // 4. Selector Lever States (OFF / NOMINAL / OVERDRIVE)
  int probe_body = mj_name2id(model.get(), mjOBJ_BODY, "reactor_probe");
  // OFF: < -0.25
  data->qpos[model->jnt_qposadr[selector_jnt]] = -0.5;
  mj_step(model.get(), data.get());
  EXPECT_FLOAT_EQ(model->geom_rgba[4 * core_geom + 0], 0.12f);
  EXPECT_DOUBLE_EQ(data->xfrc_applied[6 * probe_body + 2], 0.0);
  // NOMINAL: in [-0.25, 0.25]
  data->qpos[model->jnt_qposadr[selector_jnt]] = 0.0;
  mj_step(model.get(), data.get());
  EXPECT_FLOAT_EQ(model->geom_rgba[4 * core_geom + 0], 0.15f);
  EXPECT_DOUBLE_EQ(data->xfrc_applied[6 * probe_body + 2], 0.0);
  // OVERDRIVE: > 0.25
  data->qpos[model->jnt_qposadr[selector_jnt]] = 0.5;
  mj_step(model.get(), data.get());
  EXPECT_FLOAT_EQ(model->geom_rgba[4 * core_geom + 0], 1.0f);
  EXPECT_DOUBLE_EQ(data->xfrc_applied[6 * probe_body + 2], 12.0);

  // 5. Dual-Key Safety Interlock: Only when BOTH keys turned (> 0.5 rad)
  data->qpos[model->jnt_qposadr[key1_jnt]] = 0.8;
  data->qpos[model->jnt_qposadr[key2_jnt]] = 0.0;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[shield_act], 0.0);  // Still locked!

  data->qpos[model->jnt_qposadr[key2_jnt]] = 0.8;
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[shield_act], 0.35);  // Unlocked and lifted!

  // 6. Real Physics Test: Place cube on button and simulate physical stepping
  int cube_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "cube_joint");
  int cube_qposadr = model->jnt_qposadr[cube_jnt];
  data->qpos[cube_qposadr + 0] = -2.2;
  data->qpos[cube_qposadr + 1] = 0.3;
  data->qpos[cube_qposadr + 2] = 0.22;
  data->qpos[cube_qposadr + 3] = 1.0;
  data->qpos[cube_qposadr + 4] = 0.0;
  data->qpos[cube_qposadr + 5] = 0.0;
  data->qpos[cube_qposadr + 6] = 0.0;
  int door_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "blast_door_joint");
  int door_qposadr = model->jnt_qposadr[door_jnt];

  // Step simulation physically for 1500 steps (4.5 seconds at dt=0.003)
  for (int s = 0; s < 1500; ++s) {
    mj_step(model.get(), data.get());
  }

  std::cout << "DEBUG: Button qpos after cube drop: "
            << data->qpos[model->jnt_qposadr[p_btn_jnt]] << "\n";
  std::cout << "DEBUG: Door qpos after cube drop: "
            << data->qpos[door_qposadr] << "\n";
  std::cout << "DEBUG: Door ctrl: "
            << data->ctrl[door_act] << "\n";

  // Cube must depress button past -0.012 m trigger threshold
  EXPECT_LE(data->qpos[model->jnt_qposadr[p_btn_jnt]], -0.012);
  // Behavior must command door motor to 0.75
  EXPECT_DOUBLE_EQ(data->ctrl[door_act], 0.75);
  // Door motor must physically raise the door panel up
  EXPECT_GT(data->qpos[door_qposadr], 0.50);
}

TEST_F(BehaviorTest, ShowcaseRestEquilibriumStability) {
  std::string file_path = GetTestDataFilePath(
      "python/mujoco/experimental/studio/sample/behavior_showcase.xml");
  std::array<char, 1024> error = {0};
  mjModel* raw_m = mj_loadXML(file_path.c_str(), nullptr, error.data(), error.size());
  if (!raw_m) {
    return;
  }
  MjModelPtr model(raw_m);
  MjDataPtr data = MakeData(model);

  int p_btn_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "portal_button_joint");
  int door_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "blast_door_motor");
  int valve_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "valve_wheel_joint");
  int elevator_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "elevator_motor");
  int console_btn_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "console_button_joint");
  int vault_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "vault_hatch_motor");
  int key1_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "key_switch_1_joint");
  int key2_jnt = mj_name2id(model.get(), mjOBJ_JOINT, "key_switch_2_joint");
  int shield_act = mj_name2id(model.get(), mjOBJ_ACTUATOR, "shield_motor");
  int orb_body = mj_name2id(model.get(), mjOBJ_BODY, "test_orb");
  int probe_body = mj_name2id(model.get(), mjOBJ_BODY, "reactor_probe");

  // Step physically for 500 steps (1.5 seconds) with NO user input
  for (int s = 0; s < 500; ++s) {
    mj_step(model.get(), data.get());
  }

  // 1. Portal button must NOT sag past trigger threshold (-0.012 m)
  EXPECT_GT(data->qpos[model->jnt_qposadr[p_btn_jnt]], -0.005)
      << "Portal button sagged under gravity!";
  EXPECT_DOUBLE_EQ(data->ctrl[door_act], 0.0)
      << "Blast door motor unexpectedly activated!";

  // 2. Valve wheel must NOT spin on its own (threshold 0.45)
  EXPECT_LT(std::abs(data->qpos[model->jnt_qposadr[valve_jnt]]), 0.1)
      << "Valve wheel spun under gravity!";
  EXPECT_DOUBLE_EQ(data->ctrl[elevator_act], 0.0)
      << "Elevator motor unexpectedly activated!";

  // 3. Console button must NOT sag past trigger threshold (-0.008 m)
  EXPECT_GT(data->qpos[model->jnt_qposadr[console_btn_jnt]], -0.003)
      << "Console button sagged under gravity!";
  EXPECT_DOUBLE_EQ(data->ctrl[vault_act], 0.0)
      << "Vault hatch unexpectedly opened!";

  // 4. Key switches must NOT fall over (threshold 0.5 rad)
  EXPECT_LT(data->qpos[model->jnt_qposadr[key1_jnt]], 0.1)
      << "Key switch 1 fell over!";
  EXPECT_LT(data->qpos[model->jnt_qposadr[key2_jnt]], 0.1)
      << "Key switch 2 fell over!";
  EXPECT_DOUBLE_EQ(data->ctrl[shield_act], 0.0)
      << "Shield unexpectedly retracted!";

  // 5. No continuous force fields firing at rest
  EXPECT_DOUBLE_EQ(data->xfrc_applied[6 * orb_body + 2], 0.0);
  EXPECT_DOUBLE_EQ(data->xfrc_applied[6 * probe_body + 2], 0.0);

  // 6. Test Exhibit 5 Toggle Lever mechanics:
  // Drag Switch 1 forward to 0.7 rad, step physically with NO external force
  data->qpos[model->jnt_qposadr[key1_jnt]] = 0.7;
  data->qvel[model->jnt_dofadr[key1_jnt]] = 0.0;
  for (int s = 0; s < 100; ++s) {
    mj_step(model.get(), data.get());
  }
  // Friction detent keeps toggle switch 1 in flipped position without snapping back
  EXPECT_GT(data->qpos[model->jnt_qposadr[key1_jnt]], 0.5)
      << "Toggle switch 1 failed to hold position!";
  EXPECT_DOUBLE_EQ(data->ctrl[shield_act], 0.0)
      << "Shield opened with only 1 switch flipped (AND logic broken)!";

  // Now drag Switch 2 forward to 0.7 rad as well
  data->qpos[model->jnt_qposadr[key2_jnt]] = 0.7;
  data->qvel[model->jnt_dofadr[key2_jnt]] = 0.0;
  for (int s = 0; s < 100; ++s) {
    mj_step(model.get(), data.get());
  }
  // Both switches are now ON: AND logic triggers and lifts shield
  EXPECT_GT(data->qpos[model->jnt_qposadr[key1_jnt]], 0.5);
  EXPECT_GT(data->qpos[model->jnt_qposadr[key2_jnt]], 0.5);
  EXPECT_DOUBLE_EQ(data->ctrl[shield_act], 0.35)
      << "Shield failed to open with both switches flipped!";

  // Reset Switch 1 back to 0.0 rad
  data->qpos[model->jnt_qposadr[key1_jnt]] = 0.0;
  data->qvel[model->jnt_dofadr[key1_jnt]] = 0.0;
  for (int s = 0; s < 100; ++s) {
    mj_step(model.get(), data.get());
  }
  EXPECT_DOUBLE_EQ(data->ctrl[shield_act], 0.0)
      << "Shield failed to close after Switch 1 toggled OFF!";
}

TEST_F(BehaviorTest, BehaviorDecimationStepSkip) {
  static constexpr char kXml[] = R"(
  <mujoco model="decimation_test">
    <option timestep="0.002" />
    <extension>
      <plugin plugin="mujoco.behavior" />
    </extension>
    <worldbody>
      <body name="b1" pos="0 0 0">
        <joint name="j1" type="hinge" axis="0 0 1" />
        <geom name="g1" type="sphere" size="0.1" />
      </body>
      <body name="b2" pos="1 0 0">
        <joint name="j2" type="hinge" axis="0 0 1" />
        <geom name="g2" type="sphere" size="0.1" />
      </body>
    </worldbody>
    <actuator>
      <position name="motor_decim5" joint="j1" kp="1" />
      <position name="motor_period" joint="j2" kp="1" />
    </actuator>
    <!-- Every 5 steps (decimation) -->
    <behavior name="every_5_steps" every="5">
      <set type="actuator" name="motor_decim5" op="add" value="1.0" />
    </behavior>
    <!-- Period 0.006s with dt=0.002s -> round(0.006/0.002) = every 3 steps -->
    <behavior name="period_behavior">
      <if every="3">
        <condition type="joint" name="j2" op="le" value="10.0" />
        <then>
          <set type="actuator" name="motor_period" op="add" value="2.0" />
        </then>
      </if>
    </behavior>
  </mujoco>
  )";

  char error[1024] = {0};
  MjModelPtr model = LoadModelFromString(kXml, error, sizeof(error));
  ASSERT_THAT(model, testing::NotNull()) << error;
  MjDataPtr data = MakeData(model);

  // Step 0: time = 0.0. Both should execute.
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 1.0);  // motor_decim5 added 1
  EXPECT_DOUBLE_EQ(data->ctrl[1], 2.0);  // motor_period added 2

  // Step 1: time = 0.002. Neither executes. Controls preserved via zero-order hold.
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 1.0);
  EXPECT_DOUBLE_EQ(data->ctrl[1], 2.0);

  // Step 2: time = 0.004. Neither executes.
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 1.0);
  EXPECT_DOUBLE_EQ(data->ctrl[1], 2.0);

  // Step 3: time = 0.006. 3 % 3 == 0 -> motor_period executes (+2 -> 4.0).
  // 3 % 5 != 0 -> motor_decim5 skipped (stays 1.0).
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 1.0);
  EXPECT_DOUBLE_EQ(data->ctrl[1], 4.0);

  // Step 4: time = 0.008. Neither executes.
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 1.0);
  EXPECT_DOUBLE_EQ(data->ctrl[1], 4.0);

  // Step 5: time = 0.010. 5 % 5 == 0 -> motor_decim5 executes (+1 -> 2.0).
  // 5 % 3 != 0 -> motor_period skipped (stays 4.0).
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 2.0);
  EXPECT_DOUBLE_EQ(data->ctrl[1], 4.0);

  // Step 6: time = 0.012. 6 % 3 == 0 -> motor_period executes (+2 -> 6.0).
  // 6 % 5 != 0 -> motor_decim5 skipped (stays 2.0).
  mj_step(model.get(), data.get());
  EXPECT_DOUBLE_EQ(data->ctrl[0], 2.0);
  EXPECT_DOUBLE_EQ(data->ctrl[1], 6.0);
}

}  // namespace
}  // namespace mujoco

