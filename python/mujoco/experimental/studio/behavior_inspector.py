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
"""Behavior Blueprint Inspector plugin for MuJoCo PyStudio.

Provides a live execution tree and Unreal Blueprint-style execution visualizer
for declarative MJCF asset behaviors (<behavior> tags). Displays live condition
evaluations, active execution wires/branches, variable state, compiled Level 1
bytecode, and real-time state transition events.
"""

from collections.abc import Sequence
import dataclasses
import enum
import math
import os
import time
from typing import Any, Optional
import xml.etree.ElementTree as ET

import mujoco
from mujoco.experimental.studio import messages
from mujoco.experimental.studio import viewer_app
import numpy as np

try:
  from mujoco.experimental.dear_imgui import dear_imgui as imgui
except ImportError:
  import imgui


# -----------------------------------------------------------------------------
# Behavior AST Definitions
# -----------------------------------------------------------------------------

class TargetType(enum.Enum):
  UNKNOWN = "unknown"
  SENSOR = "sensor"
  JOINT = "joint"
  ACTUATOR = "actuator"
  GEOM = "geom"
  SITE = "site"
  BODY = "body"
  LIGHT = "light"
  VAR = "var"
  TIME = "time"


class ConditionOp(enum.Enum):
  GT = "gt"
  LT = "lt"
  GE = "ge"
  LE = "le"
  EQ = "eq"
  NE = "ne"
  IN_RANGE = "in_range"
  OUT_RANGE = "out_range"


class ActionOp(enum.Enum):
  SET = "set"
  ADD = "add"
  SCALE = "scale"
  CLAMP = "clamp"


class LogicType(enum.Enum):
  CONDITION = "condition"
  AND = "and"
  OR = "or"
  NOT = "not"


@dataclasses.dataclass
class ConditionNode:
  logic_type: LogicType = LogicType.CONDITION
  target_type: TargetType = TargetType.UNKNOWN
  name: str = ""
  field: str = "data"
  index: int = 0
  op: ConditionOp = ConditionOp.GT
  values: list[float] = dataclasses.field(default_factory=list)
  children: list["ConditionNode"] = dataclasses.field(default_factory=list)
  step_skip: int = 1
  period: float = 0.0


@dataclasses.dataclass
class ActionNode:
  target_type: TargetType = TargetType.UNKNOWN
  name: str = ""
  field: str = "ctrl"
  index: int = -1
  op: ActionOp = ActionOp.SET
  values: list[float] = dataclasses.field(default_factory=list)


class StatementNode:
  pass


@dataclasses.dataclass
class IfBranch:
  condition: Optional[ConditionNode]
  actions: list[ActionNode]


@dataclasses.dataclass
class IfStatement(StatementNode):
  if_condition: Optional[ConditionNode]
  then_actions: list[ActionNode]
  elif_branches: list[IfBranch] = dataclasses.field(default_factory=list)
  else_actions: list[ActionNode] = dataclasses.field(default_factory=list)
  step_skip: int = 1
  period: float = 0.0


@dataclasses.dataclass
class WhileStatement(StatementNode):
  condition: Optional[ConditionNode]
  actions: list[ActionNode]
  max_iterations: int = 1000


@dataclasses.dataclass
class ForStatement(StatementNode):
  var_name: str
  from_val: float
  to_val: float
  step: float
  actions: list[ActionNode]


@dataclasses.dataclass
class SetStatement(StatementNode):
  action: ActionNode


@dataclasses.dataclass
class BehaviorDefinition:
  name: str = "default_behavior"
  step_skip: int = 1
  period: float = 0.0
  default_vars: dict[str, float] = dataclasses.field(default_factory=dict)
  statements: list[StatementNode] = dataclasses.field(default_factory=list)
  raw_xml: str = ""


# -----------------------------------------------------------------------------
# Level 1 Bytecode VM Representation for Inspector
# -----------------------------------------------------------------------------

class BytecodeOp(enum.Enum):
  JMP_IF_FALSE = "kJmpIfFalse"
  JMP_IF_TRUE = "kJmpIfTrue"
  JMP = "kJmp"
  JMP_IF_STEP_SKIP = "kJmpIfStepSkip"
  ACTION = "kAction"


@dataclasses.dataclass
class BytecodeInstruction:
  pc: int
  op: BytecodeOp
  target_pc: int = -1
  operand: str = ""
  comment: str = ""
  step_skip: int = 1


# -----------------------------------------------------------------------------
# Transition Event for Rolling History
# -----------------------------------------------------------------------------

@dataclasses.dataclass
class TransitionEvent:
  sim_time: float
  behavior_name: str
  description: str
  old_state: str
  new_state: str
  active_trigger: str


# -----------------------------------------------------------------------------
# Color Palette for Blueprint Rendering
# -----------------------------------------------------------------------------

class BlueprintColors:
  ACTIVE_GREEN = imgui.Vec4(0.2, 1.0, 0.4, 1.0)
  ACTIVE_BG_GREEN = imgui.Vec4(0.05, 0.25, 0.08, 0.8)
  ACTIVE_BG_FALSE = imgui.Vec4(0.25, 0.08, 0.05, 0.8)
  INACTIVE_GRAY = imgui.Vec4(0.55, 0.55, 0.55, 0.8)
  DIM_BG = imgui.Vec4(0.12, 0.12, 0.14, 0.7)
  BRANCH_TRUE = imgui.Vec4(0.2, 0.9, 0.3, 1.0)
  BRANCH_FALSE = imgui.Vec4(0.9, 0.45, 0.2, 1.0)
  GOLD_ACCENT = imgui.Vec4(1.0, 0.85, 0.2, 1.0)
  CYAN_ACCENT = imgui.Vec4(0.25, 0.85, 1.0, 1.0)
  CARD_HEADER_BG = imgui.Vec4(0.15, 0.18, 0.22, 0.9)
  BADGE_PASS_BG = imgui.Vec4(0.1, 0.4, 0.15, 1.0)
  BADGE_FAIL_BG = imgui.Vec4(0.3, 0.15, 0.15, 1.0)
  EVENT_HEADER_BG = imgui.Vec4(0.45, 0.12, 0.14, 0.95)
  BRANCH_HEADER_BG = imgui.Vec4(0.18, 0.24, 0.36, 0.95)
  ACTION_HEADER_ACTIVE_TRUE = imgui.Vec4(0.10, 0.40, 0.16, 0.95)
  ACTION_HEADER_ACTIVE_FALSE = imgui.Vec4(0.45, 0.22, 0.06, 0.95)
  ACTION_HEADER_IDLE = imgui.Vec4(0.18, 0.18, 0.20, 0.7)
  CARD_NEUTRAL_BORDER = imgui.Vec4(0.25, 0.35, 0.45, 0.8)
  CARD_NEUTRAL_BG = imgui.Vec4(0.11, 0.12, 0.15, 0.85)


def _begin_node_card(
    card_id: str,
    border_color: imgui.Vec4,
    bg_color: imgui.Vec4,
    width: float = 0.0,
    height: float = 0.0,
) -> bool:
  """Helper to begin a styled Dear ImGui child node card with border & padding."""
  imgui.PushStyleColor(imgui.Col.ChildBg, bg_color)
  imgui.PushStyleColor(imgui.Col.Border, border_color)
  imgui.PushStyleVar(imgui.StyleVar.ChildRounding, 6.0)
  imgui.PushStyleVar(imgui.StyleVar.ChildBorderSize, 2.0)
  imgui.PushStyleVar(imgui.StyleVar.WindowPadding, imgui.Vec2(10.0, 10.0))
  child_flags = int(imgui.ChildFlags.Borders)
  if height <= 0.0:
    child_flags |= int(imgui.ChildFlags.AutoResizeY)
  return imgui.BeginChild(card_id, imgui.Vec2(width, max(0.0, height)), child_flags)


def _end_node_card() -> None:
  """Helper to close a styled Dear ImGui child node card."""
  imgui.EndChild()
  imgui.PopStyleVar(3)
  imgui.PopStyleColor(2)


def _draw_node_banner(
    title: str,
    subtitle: str = "",
    banner_bg: Optional[imgui.Vec4] = None,
    title_color: Optional[imgui.Vec4] = None,
) -> None:
  """Draws an Unreal Blueprint-style solid header banner at the top of a card."""
  bg = banner_bg or BlueprintColors.CARD_HEADER_BG
  tc = title_color or BlueprintColors.CYAN_ACCENT
  imgui.PushStyleColor(imgui.Col.Button, bg)
  imgui.PushStyleColor(imgui.Col.ButtonHovered, bg)
  imgui.PushStyleColor(imgui.Col.ButtonActive, bg)
  imgui.PushStyleColor(imgui.Col.Text, tc)
  imgui.Button(title, imgui.Vec2(-1.0, 26.0))
  imgui.PopStyleColor(4)
  if subtitle:
    imgui.TextDisabled(subtitle)
  imgui.Spacing()


# -----------------------------------------------------------------------------
# Main Behavior Inspector Plugin
# -----------------------------------------------------------------------------

class BehaviorInspector:
  """PyStudio viewer plugin providing live Blueprint-style behavior inspection."""

  def __init__(self) -> None:
    self._app: Optional[viewer_app.ViewerApp] = None
    self._behaviors: list[BehaviorDefinition] = []
    self._vars: dict[str, float] = {}
    self._prev_branch_states: dict[str, str] = {}
    self._transition_log: list[TransitionEvent] = []
    self._bytecode: list[BytecodeInstruction] = []
    self._id_cache: dict[tuple[int, str], int] = {}
    self._model_path: str = ""
    self._raw_xml_text: str = ""
    self._step_counter: int = 0
    self._last_time: float = 0.0

    # User preferences
    self._show_live_values: bool = True
    self._show_bytecode: bool = False
    self._auto_scroll_log: bool = True
    self._filter_behavior: str = ""

  def _get_obj_id(self, model: mujoco.MjModel, obj_type: int, name: str) -> int:
    """Caches and returns MuJoCo object id for ultra-fast physics stepping."""
    key = (obj_type, name)
    obj_id = self._id_cache.get(key)
    if obj_id is None:
      obj_id = mujoco.mj_name2id(model, obj_type, name)
      self._id_cache[key] = obj_id
    return obj_id

  @messages.handler
  def on_viewer_app_init(self, event: viewer_app.ViewerAppInitEvent) -> None:
    """Caches ViewerApp reference."""
    assert isinstance(event.viewer_app, viewer_app.ViewerApp)
    self._app = event.viewer_app

  @messages.handler
  def on_model(self, event: messages.ModelEvent) -> None:
    """Dispatched when a model is loaded or reloaded."""
    self._model_path = event.path or ""
    self._behaviors.clear()
    self._vars.clear()
    self._prev_branch_states.clear()
    self._transition_log.clear()
    self._bytecode.clear()
    self._id_cache.clear()

    # 1. Try parsing from file path if valid
    if self._model_path and os.path.isfile(self._model_path):
      try:
        with open(self._model_path, "r", encoding="utf-8") as f:
          self._raw_xml_text = f.read()
        self._load_from_xml_string(
            self._raw_xml_text, base_dir=os.path.dirname(self._model_path)
        )
      except Exception as e:
        print(f"[BehaviorInspector] Error reading file {self._model_path}: {e}")

    # Fallback: if loading scene.xml didn't yield behaviors, check if model.xml exists next to it
    if not self._behaviors and self._model_path and os.path.isfile(self._model_path):
      model_dir = os.path.dirname(self._model_path)
      alt_filename = "model.xml" if not self._model_path.endswith("model.xml") else "scene.xml"
      alt_path = os.path.join(model_dir, alt_filename)
      if os.path.isfile(alt_path):
        try:
          with open(alt_path, "r", encoding="utf-8") as f:
            self._load_from_xml_string(f.read(), base_dir=model_dir)
        except Exception:
          pass

    # 2. If no behaviors found yet, check model.plugin_attr
    if not self._behaviors and event.model and event.model.nplugin > 0:
      self._extract_from_model_plugins(event.model)

    # Initialize default variables
    for b in self._behaviors:
      self._vars.update(b.default_vars)

    # Compile bytecode representation
    self._compile_bytecode()

  def _load_from_xml_string(
      self, xml_string: str, base_dir: Optional[str] = None
  ) -> None:
    """Parses all <behavior> elements from XML string, recursing on <include>."""
    try:
      root = ET.fromstring(xml_string)
    except ET.ParseError:
      # If snippet, wrap in dummy root
      try:
        root = ET.fromstring(f"<root>{xml_string}</root>")
      except ET.ParseError:
        return

    for elem in root.iter("behavior"):
      b = self._parse_behavior_element(elem)
      self._behaviors.append(b)

    # Resolve any included XML files
    if base_dir:
      for inc in root.iter("include"):
        inc_file = inc.attrib.get("file", "")
        if inc_file:
          inc_path = os.path.join(base_dir, inc_file)
          if os.path.isfile(inc_path):
            try:
              with open(inc_path, "r", encoding="utf-8") as f:
                inc_text = f.read()
              self._load_from_xml_string(
                  inc_text, base_dir=os.path.dirname(inc_path)
              )
            except Exception as e:
              print(f"[BehaviorInspector] Error reading include {inc_path}: {e}")

  def _extract_from_model_plugins(self, model: mujoco.MjModel) -> None:
    """Extracts behavior XML attributes from compiled mjModel plugins."""
    try:
      attr_bytes = [chr(c) for c in model.plugin_attr]
      attr_string = "".join(attr_bytes)
      attributes = attr_string.split(chr(0))

      for p in range(model.nplugin):
        # Read the first attribute string at plugin_attradr[p]
        adr = model.plugin_attradr[p]
        sub = attr_string[adr:]
        first_attr = sub.split(chr(0))[0] if chr(0) in sub else sub
        if "<behavior" in first_attr:
          self._load_from_xml_string(first_attr)
    except Exception as e:
      print(f"[BehaviorInspector] Error extracting plugin attrs: {e}")

  def _parse_behavior_element(self, elem: ET.Element) -> BehaviorDefinition:
    """Constructs BehaviorDefinition AST from XML Element."""
    name = elem.attrib.get("name", "behavior")
    step_skip = int(elem.attrib.get("step_skip", "1"))
    if "every" in elem.attrib:
      step_skip = int(elem.attrib.get("every", "1"))
    period = float(elem.attrib.get("period", "0.0"))
    b = BehaviorDefinition(
        name=name,
        step_skip=step_skip,
        period=period,
        raw_xml=ET.tostring(elem, encoding="unicode"),
    )

    for child in elem:
      tag = child.tag.lower()
      if tag == "var":
        var_name = child.attrib.get("name")
        default_val = float(child.attrib.get("default", "0.0"))
        if var_name:
          b.default_vars[var_name] = default_val
      elif tag == "if":
        b.statements.append(self._parse_if(child))
      elif tag == "while":
        b.statements.append(self._parse_while(child))
      elif tag == "for":
        b.statements.append(self._parse_for(child))
      elif tag in ("set", "action"):
        b.statements.append(SetStatement(action=self._parse_action(child)))

    return b

  def _parse_condition(self, elem: ET.Element) -> ConditionNode:
    tag = elem.tag.lower()
    step_skip = int(elem.attrib.get("step_skip", "1"))
    if "every" in elem.attrib:
      step_skip = int(elem.attrib.get("every", "1"))
    period = float(elem.attrib.get("period", "0.0"))

    if tag == "and":
      return ConditionNode(
          logic_type=LogicType.AND,
          children=[self._parse_condition(c) for c in elem],
          step_skip=step_skip,
          period=period,
      )
    if tag == "or":
      return ConditionNode(
          logic_type=LogicType.OR,
          children=[self._parse_condition(c) for c in elem],
          step_skip=step_skip,
          period=period,
      )
    if tag == "not":
      return ConditionNode(
          logic_type=LogicType.NOT,
          children=[self._parse_condition(c) for c in elem],
          step_skip=step_skip,
          period=period,
      )

    target_type_str = elem.attrib.get("type", "unknown").lower()
    try:
      target_type = TargetType(target_type_str)
    except ValueError:
      target_type = TargetType.UNKNOWN

    name = elem.attrib.get("name", "")
    field = elem.attrib.get("field", "qpos" if target_type == TargetType.JOINT else "data")
    index = int(elem.attrib.get("index", "0"))
    op_str = elem.attrib.get("op", "gt").lower()
    try:
      op = ConditionOp(op_str)
    except ValueError:
      op = ConditionOp.GT

    val_str = elem.attrib.get("value", "")
    values = [float(v) for v in val_str.split()] if val_str else []

    return ConditionNode(
        logic_type=LogicType.CONDITION,
        target_type=target_type,
        name=name,
        field=field,
        index=index,
        op=op,
        values=values,
        step_skip=step_skip,
        period=period,
    )

  def _parse_action(self, elem: ET.Element) -> ActionNode:
    target_type_str = elem.attrib.get("type", "unknown").lower()
    try:
      target_type = TargetType(target_type_str)
    except ValueError:
      target_type = TargetType.UNKNOWN

    name = elem.attrib.get("name", "")
    field = elem.attrib.get("field", "ctrl" if target_type == TargetType.ACTUATOR else "rgba")
    index = int(elem.attrib.get("index", "-1"))
    op_str = elem.attrib.get("op", "set").lower()
    try:
      op = ActionOp(op_str)
    except ValueError:
      op = ActionOp.SET

    val_str = elem.attrib.get("value", "")
    values = [float(v) for v in val_str.split()] if val_str else []

    return ActionNode(
        target_type=target_type,
        name=name,
        field=field,
        index=index,
        op=op,
        values=values,
    )

  def _parse_if(self, elem: ET.Element) -> IfStatement:
    if_cond: Optional[ConditionNode] = None
    then_actions: list[ActionNode] = []
    elif_branches: list[IfBranch] = []
    else_actions: list[ActionNode] = []

    step_skip = int(elem.attrib.get("step_skip", "1"))
    if "every" in elem.attrib:
      step_skip = int(elem.attrib.get("every", "1"))
    period = float(elem.attrib.get("period", "0.0"))

    for child in elem:
      tag = child.tag.lower()
      if tag in ("condition", "and", "or", "not"):
        if_cond = self._parse_condition(child)
      elif tag == "then":
        then_actions = [self._parse_action(c) for c in child if c.tag.lower() in ("set", "action")]
      elif tag == "elif":
        elif_cond = None
        elif_acts: list[ActionNode] = []
        for elif_child in child:
          if elif_child.tag.lower() in ("condition", "and", "or", "not"):
            elif_cond = self._parse_condition(elif_child)
          elif elif_child.tag.lower() == "then":
            elif_acts = [self._parse_action(c) for c in elif_child if c.tag.lower() in ("set", "action")]
        if elif_cond:
          elif_branches.append(IfBranch(condition=elif_cond, actions=elif_acts))
      elif tag == "else":
        else_actions = [self._parse_action(c) for c in child if c.tag.lower() in ("set", "action")]

    if step_skip <= 1 and period <= 0.0 and if_cond:
      if if_cond.step_skip > 1:
        step_skip = if_cond.step_skip
      if if_cond.period > 0.0:
        period = if_cond.period

    return IfStatement(
        if_condition=if_cond,
        then_actions=then_actions,
        elif_branches=elif_branches,
        else_actions=else_actions,
        step_skip=step_skip,
        period=period,
    )

  def _parse_while(self, elem: ET.Element) -> WhileStatement:
    cond = None
    actions: list[ActionNode] = []
    for child in elem:
      tag = child.tag.lower()
      if tag in ("condition", "and", "or", "not"):
        cond = self._parse_condition(child)
      elif tag in ("set", "action"):
        actions.append(self._parse_action(child))
    return WhileStatement(condition=cond, actions=actions)

  def _parse_for(self, elem: ET.Element) -> ForStatement:
    var_name = elem.attrib.get("var", "i")
    from_val = float(elem.attrib.get("from", "0.0"))
    to_val = float(elem.attrib.get("to", "1.0"))
    step = float(elem.attrib.get("step", "1.0"))
    actions = [self._parse_action(c) for c in elem if c.tag.lower() in ("set", "action")]
    return ForStatement(var_name=var_name, from_val=from_val, to_val=to_val, step=step, actions=actions)

  # ---------------------------------------------------------------------------
  # Live Evaluation Logic
  # ---------------------------------------------------------------------------

  def _read_target_value(self, target_type: TargetType, name: str, field: str, index: int,
                         model: mujoco.MjModel, data: mujoco.MjData,
                         format_strings: bool = True) -> tuple[float, str]:
    """Reads live hardware/state value from MuJoCo model and data."""
    val = 0.0
    status_str = ""

    if target_type == TargetType.JOINT:
      jnt_id = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_JOINT), name)
      if jnt_id >= 0 and jnt_id < model.njnt:
        if field == "qvel":
          adr = model.jnt_dofadr[jnt_id] + max(0, index)
          val = float(data.qvel[adr])
          if format_strings:
            status_str = f"qvel={val:.3f} rad/s"
        elif field == "qfrc_applied":
          adr = model.jnt_dofadr[jnt_id] + max(0, index)
          val = float(data.qfrc_applied[adr])
          if format_strings:
            status_str = f"qfrc={val:.3f} N*m"
        else:
          adr = model.jnt_qposadr[jnt_id] + max(0, index)
          val = float(data.qpos[adr])
          if format_strings:
            status_str = f"qpos={val:.3f} rad"
      elif format_strings:
        status_str = f"joint '{name}' not found"

    elif target_type == TargetType.SENSOR:
      sid = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_SENSOR), name)
      if sid >= 0 and sid < model.nsensor:
        adr = model.sensor_adr[sid] + max(0, index)
        val = float(data.sensordata[adr])
        if format_strings:
          status_str = f"sensor={val:.3f}"
      elif format_strings:
        status_str = f"sensor '{name}' not found"

    elif target_type == TargetType.ACTUATOR:
      act_id = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), name)
      if act_id >= 0 and act_id < model.nu:
        if field == "force":
          val = float(data.actuator_force[act_id])
          if format_strings:
            status_str = f"force={val:.3f}"
        elif field == "velocity":
          val = float(data.actuator_velocity[act_id])
          if format_strings:
            status_str = f"vel={val:.3f}"
        elif field == "length":
          val = float(data.actuator_length[act_id])
          if format_strings:
            status_str = f"length={val:.3f}"
        else:
          val = float(data.ctrl[act_id])
          if format_strings:
            status_str = f"ctrl={val:.3f}"
      elif format_strings:
        status_str = f"actuator '{name}' not found"

    elif target_type == TargetType.TIME:
      val = float(data.time)
      if format_strings:
        status_str = f"time={val:.3f} s"

    elif target_type == TargetType.VAR:
      val = self._vars.get(name, 0.0)
      if format_strings:
        status_str = f"var '{name}'={val:.3f}"

    elif target_type == TargetType.GEOM:
      gid = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_GEOM), name)
      if gid >= 0 and gid < model.ngeom:
        if field == "rgba":
          idx = max(0, min(3, index))
          val = float(model.geom_rgba[gid, idx])
          if format_strings:
            status_str = f"rgba[{idx}]={val:.2f}"
        else:
          idx = max(0, min(2, index))
          val = float(data.geom_xpos[gid, idx])
          if format_strings:
            status_str = f"xpos[{idx}]={val:.3f}"

    elif target_type == TargetType.SITE:
      sid = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_SITE), name)
      if sid >= 0 and sid < model.nsite:
        if field == "rgba":
          idx = max(0, min(3, index if index >= 0 else 0))
          val = float(model.site_rgba[sid, idx])
          if format_strings:
            status_str = f"rgba[{idx}]={val:.2f}"
        else:
          idx = max(0, min(2, index if index >= 0 else 0))
          val = float(data.site_xpos[sid, idx])
          if format_strings:
            status_str = f"xpos[{idx}]={val:.3f}"
      elif format_strings:
        status_str = f"site '{name}' not found"

    elif target_type == TargetType.LIGHT:
      lid = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_LIGHT), name)
      if lid >= 0 and lid < model.nlight:
        if field == "active":
          val = float(model.light_active[lid])
          if format_strings:
            status_str = f"active={int(val)}"
        else:
          val = float(model.light_diffuse[lid, 0])
          if format_strings:
            status_str = f"diffuse={val:.2f}"
      elif format_strings:
        status_str = f"light '{name}' not found"

    return val, status_str

  def _evaluate_condition(self, node: ConditionNode, model: mujoco.MjModel,
                          data: mujoco.MjData,
                          format_strings: bool = True) -> tuple[bool, str, list[tuple[bool, str]]]:
    """Recursively evaluates condition and returns (is_true, summary_str, child_summaries)."""
    if node.logic_type == LogicType.AND:
      child_evals = [self._evaluate_condition(c, model, data, format_strings) for c in node.children]
      all_true = all(ce[0] for ce in child_evals)
      if format_strings:
        children_info = [(ce[0], ce[1]) for ce in child_evals]
        return all_true, f"AND ({len(node.children)} conditions)", children_info
      return all_true, "", []

    if node.logic_type == LogicType.OR:
      child_evals = [self._evaluate_condition(c, model, data, format_strings) for c in node.children]
      any_true = any(ce[0] for ce in child_evals)
      if format_strings:
        children_info = [(ce[0], ce[1]) for ce in child_evals]
        return any_true, f"OR ({len(node.children)} conditions)", children_info
      return any_true, "", []

    if node.logic_type == LogicType.NOT:
      if not node.children:
        return True, "NOT (empty)" if format_strings else "", []
      ce = self._evaluate_condition(node.children[0], model, data, format_strings)
      not_true = not ce[0]
      if format_strings:
        return not_true, f"NOT ({ce[1]})", [(ce[0], ce[1])]
      return not_true, "", []

    # Leaf Condition
    val, live_str = self._read_target_value(
        node.target_type, node.name, node.field, node.index, model, data, format_strings
    )
    thresh = node.values[0] if node.values else 0.0

    passed = False
    if node.op == ConditionOp.GT:
      passed = val > thresh
    elif node.op == ConditionOp.LT:
      passed = val < thresh
    elif node.op == ConditionOp.GE:
      passed = val >= thresh
    elif node.op == ConditionOp.LE:
      passed = val <= thresh
    elif node.op == ConditionOp.EQ:
      passed = math.isclose(val, thresh, abs_tol=1e-5)
    elif node.op == ConditionOp.NE:
      passed = not math.isclose(val, thresh, abs_tol=1e-5)
    elif node.op == ConditionOp.IN_RANGE and len(node.values) >= 2:
      passed = node.values[0] <= val <= node.values[1]
    elif node.op == ConditionOp.OUT_RANGE and len(node.values) >= 2:
      passed = val < node.values[0] or val > node.values[1]

    if not format_strings:
      return passed, "", []

    op_symbol = ""
    if node.op == ConditionOp.GT:
      op_symbol = f"> {thresh:.3f}"
    elif node.op == ConditionOp.LT:
      op_symbol = f"< {thresh:.3f}"
    elif node.op == ConditionOp.GE:
      op_symbol = f">= {thresh:.3f}"
    elif node.op == ConditionOp.LE:
      op_symbol = f"<= {thresh:.3f}"
    elif node.op == ConditionOp.EQ:
      op_symbol = f"== {thresh:.3f}"
    elif node.op == ConditionOp.NE:
      op_symbol = f"!= {thresh:.3f}"
    elif node.op == ConditionOp.IN_RANGE and len(node.values) >= 2:
      op_symbol = f"IN [{node.values[0]:.2f}, {node.values[1]:.2f}]"
    elif node.op == ConditionOp.OUT_RANGE and len(node.values) >= 2:
      op_symbol = f"OUT [{node.values[0]:.2f}, {node.values[1]:.2f}]"

    summary = f"{node.target_type.value} '{node.name}'.{node.field} ({live_str}) {op_symbol}"
    return passed, summary, []

  def _compile_bytecode(self) -> None:
    """Compiles behavior AST into a human-readable Level 1 instruction list."""
    self._bytecode.clear()
    pc = 0

    for b in self._behaviors:
      if b.step_skip > 1:
        self._bytecode.append(BytecodeInstruction(
            pc=pc,
            op=BytecodeOp.JMP_IF_STEP_SKIP,
            target_pc=-1,
            operand=f"step % {b.step_skip} != 0",
            comment=f"Behavior decimation: every {b.step_skip} steps",
            step_skip=b.step_skip,
        ))
        pc += 1

      for stmt in b.statements:
        if isinstance(stmt, IfStatement):
          stmt_step_skip = stmt.step_skip
          if stmt_step_skip <= 1 and stmt.if_condition and stmt.if_condition.step_skip > 1:
            stmt_step_skip = stmt.if_condition.step_skip

          if stmt_step_skip > 1:
            self._bytecode.append(BytecodeInstruction(
                pc=pc,
                op=BytecodeOp.JMP_IF_STEP_SKIP,
                target_pc=pc + len(stmt.then_actions) + len(stmt.else_actions) + 3,
                operand=f"step % {stmt_step_skip} != 0",
                comment=f"Decimation skip: every {stmt_step_skip} steps",
                step_skip=stmt_step_skip,
            ))
            pc += 1

          cond_str = "condition"
          if stmt.if_condition:
            cond_str = f"{stmt.if_condition.name}.{stmt.if_condition.field} {stmt.if_condition.op.value}"
          self._bytecode.append(BytecodeInstruction(
              pc=pc,
              op=BytecodeOp.JMP_IF_FALSE,
              target_pc=pc + len(stmt.then_actions) + 2,
              operand=cond_str,
              comment="Jump to ELSE if condition is false",
          ))
          pc += 1

          for act in stmt.then_actions:
            self._bytecode.append(BytecodeInstruction(
                pc=pc,
                op=BytecodeOp.ACTION,
                operand=f"{act.target_type.value} '{act.name}' {act.op.value} {act.values}",
                comment="THEN action execution",
            ))
            pc += 1

          self._bytecode.append(BytecodeInstruction(
              pc=pc,
              op=BytecodeOp.JMP,
              target_pc=pc + len(stmt.else_actions) + 1,
              comment="Jump past ELSE branch",
          ))
          pc += 1

          for act in stmt.else_actions:
            self._bytecode.append(BytecodeInstruction(
                pc=pc,
                op=BytecodeOp.ACTION,
                operand=f"{act.target_type.value} '{act.name}' {act.op.value} {act.values}",
                comment="ELSE action execution",
            ))
            pc += 1

        elif isinstance(stmt, SetStatement):
          act = stmt.action
          self._bytecode.append(BytecodeInstruction(
              pc=pc,
              op=BytecodeOp.ACTION,
              operand=f"{act.target_type.value} '{act.name}' {act.op.value} {act.values}",
              comment="Unconditional action execution",
          ))
          pc += 1

  # ---------------------------------------------------------------------------
  # Simulation Execution Engine
  # ---------------------------------------------------------------------------

  def step(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Executes declarative behavior statements on model and data.

    Evaluates conditions and executes resulting actions on data.ctrl and
    visual properties each physics frame, honoring physical interactions
    via actuators rather than hard-setting qpos.
    """
    dt = float(model.opt.timestep) if model.opt.timestep > 1e-9 else 0.002
    current_step = int(round(float(data.time) / dt))

    for b in self._behaviors:
      b_step_skip = b.step_skip
      if b.period > 0.0 and dt > 0.0:
        b_step_skip = max(1, int(round(b.period / dt)))
      if b_step_skip > 1 and (current_step % b_step_skip != 0):
        continue

      for s_idx, stmt in enumerate(b.statements):
        if isinstance(stmt, IfStatement):
          stmt_step_skip = stmt.step_skip
          stmt_period = stmt.period
          if stmt_step_skip <= 1 and stmt_period <= 0.0 and stmt.if_condition:
            stmt_step_skip = stmt.if_condition.step_skip
            stmt_period = stmt.if_condition.period
          if stmt_period > 0.0 and dt > 0.0:
            stmt_step_skip = max(1, int(round(stmt_period / dt)))
          if stmt_step_skip > 1 and (current_step % stmt_step_skip != 0):
            continue

          is_true = True
          if stmt.if_condition:
            is_true, _, _ = self._evaluate_condition(
                stmt.if_condition, model, data, format_strings=False
            )
          self._update_branch_transition(
              b.name, s_idx, is_true,
              lambda s=stmt.if_condition: self._evaluate_condition(s, model, data, format_strings=True)[1] if s else "No condition",
              float(data.time),
          )
          if is_true:
            for act in stmt.then_actions:
              self._execute_action(act, model, data)
          else:
            taken_elif = False
            for elif_branch in stmt.elif_branches:
              if elif_branch.condition:
                elif_true, _, _ = self._evaluate_condition(
                    elif_branch.condition, model, data, format_strings=False
                )
                if elif_true:
                  for act in elif_branch.actions:
                    self._execute_action(act, model, data)
                  taken_elif = True
                  break
            if not taken_elif:
              for act in stmt.else_actions:
                self._execute_action(act, model, data)

        elif isinstance(stmt, SetStatement):
          self._execute_action(stmt.action, model, data)

        elif isinstance(stmt, WhileStatement):
          iters = 0
          while iters < stmt.max_iterations:
            cond_true = True
            if stmt.condition:
              cond_true, _, _ = self._evaluate_condition(
                  stmt.condition, model, data, format_strings=False
              )
            if not cond_true:
              break
            for act in stmt.actions:
              self._execute_action(act, model, data)
            iters += 1

        elif isinstance(stmt, ForStatement):
          v = stmt.from_val
          if stmt.step > 0:
            while v <= stmt.to_val:
              self._vars[stmt.var_name] = v
              for act in stmt.actions:
                self._execute_action(act, model, data)
              v += stmt.step
          elif stmt.step < 0:
            while v >= stmt.to_val:
              self._vars[stmt.var_name] = v
              for act in stmt.actions:
                self._execute_action(act, model, data)
              v += stmt.step

  def _execute_action(
      self, act: ActionNode, model: mujoco.MjModel, data: mujoco.MjData
  ) -> None:
    """Executes a single action node on actuator ctrl or visual properties."""
    if not act.values:
      return
    val = act.values[0]

    if act.target_type == TargetType.ACTUATOR:
      act_id = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), act.name)
      if 0 <= act_id < model.nu:
        if act.op == ActionOp.SET:
          data.ctrl[act_id] = val
        elif act.op == ActionOp.ADD:
          data.ctrl[act_id] += val
        elif act.op == ActionOp.SCALE:
          data.ctrl[act_id] *= val
        elif act.op == ActionOp.CLAMP and len(act.values) >= 2:
          data.ctrl[act_id] = np.clip(data.ctrl[act_id], act.values[0], act.values[1])

    elif act.target_type == TargetType.GEOM:
      gid = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_GEOM), act.name)
      if 0 <= gid < model.ngeom:
        if act.field == "rgba":
          if 0 <= act.index < 4:
            model.geom_rgba[gid, act.index] = val
          else:
            for i, v in enumerate(act.values[:4]):
              model.geom_rgba[gid, i] = v

    elif act.target_type == TargetType.SITE:
      sid = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_SITE), act.name)
      if 0 <= sid < model.nsite:
        if act.field == "rgba":
          if 0 <= act.index < 4:
            model.site_rgba[sid, act.index] = val
          else:
            for i, v in enumerate(act.values[:4]):
              model.site_rgba[sid, i] = v

    elif act.target_type == TargetType.LIGHT:
      lid = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_LIGHT), act.name)
      if 0 <= lid < model.nlight:
        if act.field == "active":
          model.light_active[lid] = int(val)
        elif act.field == "diffuse":
          for i, v in enumerate(act.values[:3]):
            model.light_diffuse[lid, i] = v
        elif act.field == "specular":
          for i, v in enumerate(act.values[:3]):
            model.light_specular[lid, i] = v

    elif act.target_type == TargetType.BODY:
      bid = self._get_obj_id(model, int(mujoco.mjtObj.mjOBJ_BODY), act.name)
      if 0 <= bid < model.nbody:
        if act.field in ("xfrc_applied", "force"):
          idx = act.index if act.index >= 0 else 0
          if 0 <= idx < 6:
            if act.op == ActionOp.SET:
              data.xfrc_applied[bid, idx] = val
            elif act.op == ActionOp.ADD:
              data.xfrc_applied[bid, idx] += val
            elif act.op == ActionOp.SCALE:
              data.xfrc_applied[bid, idx] *= val

    elif act.target_type == TargetType.VAR:
      curr = self._vars.get(act.name, 0.0)
      if act.op == ActionOp.SET:
        self._vars[act.name] = val
      elif act.op == ActionOp.ADD:
        self._vars[act.name] = curr + val
      elif act.op == ActionOp.SCALE:
        self._vars[act.name] = curr * val
      elif act.op == ActionOp.CLAMP and len(act.values) >= 2:
        self._vars[act.name] = float(np.clip(curr, act.values[0], act.values[1]))

  @messages.handler(priority=messages.Priority.LIBRARY)
  def on_step(self, event: messages.StepEvent) -> bool:
    """Dispatched every physics step. Behaviors execute natively via C++ plugin."""
    return False

  @messages.handler(priority=messages.Priority.LIBRARY)
  def on_update(self, _: messages.UpdateEvent) -> None:
    """Dispatched every frame on the viewer thread."""
    pass

  def _collect_leaf_conditions(
      self, cond: Optional[ConditionNode]
  ) -> list[ConditionNode]:
    """Recursively collects all leaf condition nodes from condition tree."""
    if cond is None:
      return []
    if cond.logic_type in (LogicType.AND, LogicType.OR, LogicType.NOT):
      leaves: list[ConditionNode] = []
      for child in cond.children:
        leaves.extend(self._collect_leaf_conditions(child))
      return leaves
    return [cond]

  # ---------------------------------------------------------------------------
  # GUI Rendering (Unreal Blueprint Execution Visualizer)
  # ---------------------------------------------------------------------------

  @messages.handler
  def on_build_gui(self, _: messages.BuildGuiEvent) -> None:
    """Draws the Behavior Blueprint & Live Execution Inspector panel."""
    if not imgui.GetCurrentContext():
      return

    app = self._app
    if app is None or app.model is None or app.data is None:
      return

    if not self._behaviors:
      return

    model = app.model
    data = app.data
    self._step_counter += 1

    # Ensure visual properties (geom_rgba, site_rgba) are evaluated and applied
    # to the viewer thread's local MjModel copy for real-time rendering.
    self.step(model, data)

    io = imgui.GetIO()
    imgui.SetNextWindowPos(
        imgui.Vec2(io.DisplaySize.x * 0.65, 30),
        imgui.Cond.FirstUseEver,
    )
    imgui.SetNextWindowSize(imgui.Vec2(500, 650), imgui.Cond.FirstUseEver)

    window_title = "Behavior Blueprint Inspector###BehaviorBlueprint"
    if not imgui.Begin(window_title):
      imgui.End()
      return

    # Top Status Bar
    self._draw_status_bar(model, data)
    imgui.Separator()

    if not self._behaviors:
      imgui.PushStyleColor(imgui.Col.Text, BlueprintColors.GOLD_ACCENT)
      imgui.Text("No MJCF <behavior> rules detected in loaded model.")
      imgui.PopStyleColor()
      imgui.Spacing()
      imgui.TextWrapped(
          "To add reactive asset behaviors, embed a <behavior> block inside your MJCF XML:\n\n"
          "  <behavior name=\"interactive_door\">\n"
          "    <if>\n"
          "      <condition type=\"joint\" name=\"dial\" field=\"qpos\" op=\"gt\" value=\"0.5\"/>\n"
          "      <then>\n"
          "        <set type=\"actuator\" name=\"motor\" field=\"ctrl\" value=\"1.57\"/>\n"
          "      </then>\n"
          "      <else>\n"
          "        <set type=\"actuator\" name=\"motor\" field=\"ctrl\" value=\"0.0\"/>\n"
          "      </else>\n"
          "    </if>\n"
          "  </behavior>"
      )
      imgui.End()
      return

    # Tab Bar
    if imgui.BeginTabBar("BehaviorViewTabs"):
      if imgui.BeginTabItem("Blueprint Graph"):
        self._draw_blueprint_tab(model, data)
        imgui.EndTabItem()

      if imgui.BeginTabItem("Variables & State"):
        self._draw_variables_tab(model, data)
        imgui.EndTabItem()

      if imgui.BeginTabItem("Transition Log"):
        self._draw_log_tab()
        imgui.EndTabItem()

      if imgui.BeginTabItem("Level 1 Bytecode"):
        self._draw_bytecode_tab()
        imgui.EndTabItem()

      if imgui.BeginTabItem("XML Source"):
        self._draw_xml_tab()
        imgui.EndTabItem()

      imgui.EndTabBar()

    imgui.End()

  def _draw_status_bar(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Draws top execution status indicator and controls."""
    # Live execution pulse indicator
    pulse = math.sin(time.time() * 6.0) > 0.0
    indicator_color = BlueprintColors.ACTIVE_GREEN if pulse else BlueprintColors.CYAN_ACCENT

    imgui.PushStyleColor(imgui.Col.Text, indicator_color)
    imgui.Text("[*]")
    imgui.PopStyleColor()
    imgui.SameLine()
    imgui.Text(f"LIVE SIMULATION  |  t = {data.time:.3f} s  |  Behaviors: {len(self._behaviors)}")

    imgui.SameLine()
    _, self._show_live_values = imgui.Checkbox("Live Values", self._show_live_values)

  def _draw_blueprint_tab(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Draws live Unreal Blueprint visual node cards with active wires."""
    node_flags = int(imgui.TreeNodeFlags.SpanAvailWidth) | int(imgui.TreeNodeFlags.DefaultOpen)

    for b_idx, b in enumerate(self._behaviors):
      header_title = f"Behavior: '{b.name}' ({len(b.statements)} statements)###beh_{b_idx}"

      imgui.PushStyleColor(imgui.Col.Header, BlueprintColors.CARD_HEADER_BG)
      open_node = imgui.TreeNodeEx(header_title, node_flags)
      imgui.PopStyleColor()

      if open_node:
        for s_idx, stmt in enumerate(b.statements):
          if isinstance(stmt, IfStatement):
            self._draw_if_blueprint(stmt, b.name, s_idx, model, data)
          elif isinstance(stmt, WhileStatement):
            self._draw_while_blueprint(stmt, s_idx, model, data)
          elif isinstance(stmt, ForStatement):
            self._draw_for_blueprint(stmt, s_idx, model, data)
          elif isinstance(stmt, SetStatement):
            self._draw_set_blueprint(stmt.action, s_idx, model, data)
        imgui.TreePop()
      imgui.Spacing()

  def _update_branch_transition(self, behavior_name: str, stmt_idx: int,
                                is_true: bool, cond_desc: Any, sim_time: float) -> str:
    """Updates transition tracking and returns current state ('THEN' or 'ELSE')."""
    state_key = f"{behavior_name}_{stmt_idx}"
    current_state = "THEN" if is_true else "ELSE"
    prev_state = self._prev_branch_states.get(state_key, None)

    if prev_state is not None and prev_state != current_state:
      desc_str = str(cond_desc()) if callable(cond_desc) else str(cond_desc)
      self._transition_log.append(TransitionEvent(
          sim_time=float(sim_time),
          behavior_name=behavior_name,
          description=f"Branch evaluated to {current_state}",
          old_state=prev_state,
          new_state=current_state,
          active_trigger=desc_str,
      ))
      if len(self._transition_log) > 100:
        self._transition_log.pop(0)
    self._prev_branch_states[state_key] = current_state
    return current_state

  def _draw_input_node_card(
      self,
      cond: ConditionNode,
      node_idx: int,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> None:
    """Renders an Input / Trigger Node Card with live telemetry gauge."""
    c_passed, _, _ = self._evaluate_condition(cond, model, data)
    val, live_str = self._read_target_value(
        cond.target_type, cond.name, cond.field, cond.index, model, data
    )

    card_id = f"InputNodeCard_{cond.name}_{cond.field}_{node_idx}"
    border_col = (
        BlueprintColors.CYAN_ACCENT
        if c_passed
        else BlueprintColors.CARD_NEUTRAL_BORDER
    )
    bg_col = BlueprintColors.CARD_NEUTRAL_BG

    if _begin_node_card(card_id, border_col, bg_col):
      target_tag = (
          "JOINT SENSOR"
          if cond.target_type in (TargetType.JOINT, TargetType.SENSOR)
          else cond.target_type.value.upper()
      )
      _draw_node_banner(
          f"[EVENT: {target_tag}]",
          f"Source: '{cond.name}'.{cond.field}",
          BlueprintColors.EVENT_HEADER_BG,
          BlueprintColors.GOLD_ACCENT,
      )

      # Live Telemetry Gauge
      imgui.Text("Live Telemetry Gauge:")
      thresh = cond.values[0] if cond.values else 1.0
      gauge_fraction = 0.5
      gauge_overlay = f"{val:.3f}"

      if cond.target_type == TargetType.JOINT:
        jnt_id = mujoco.mj_name2id(
            model, int(mujoco.mjtObj.mjOBJ_JOINT), cond.name
        )
        if 0 <= jnt_id < model.njnt and model.jnt_limited[jnt_id]:
          j_min, j_max = model.jnt_range[jnt_id]
          if j_max > j_min:
            gauge_fraction = float(
                np.clip((val - j_min) / (j_max - j_min), 0.0, 1.0)
            )
            gauge_overlay = f"{val:.3f} rad ({int(gauge_fraction * 100)}%)"
        else:
          if abs(thresh) > 1e-4:
            gauge_fraction = float(
                np.clip(val / (abs(thresh) * 2.0) + 0.5, 0.0, 1.0)
            )
          else:
            gauge_fraction = float(np.clip(val + 0.5, 0.0, 1.0))
      elif cond.op in (ConditionOp.IN_RANGE, ConditionOp.OUT_RANGE) and len(
          cond.values
      ) >= 2:
        low, high = cond.values[0], cond.values[1]
        span = high - low if high > low else 1.0
        gauge_fraction = float(np.clip((val - low) / span, 0.0, 1.0))
        gauge_overlay = f"{val:.3f} in [{low:.2f}, {high:.2f}]"
      else:
        if abs(thresh) > 1e-4:
          gauge_fraction = float(
              np.clip(abs(val) / (abs(thresh) * 1.5), 0.0, 1.0)
          )

      bar_color = (
          BlueprintColors.ACTIVE_GREEN
          if c_passed
          else BlueprintColors.CYAN_ACCENT
      )
      imgui.PushStyleColor(imgui.Col.PlotHistogram, bar_color)
      imgui.ProgressBar(gauge_fraction, imgui.Vec2(-1.0, 18.0), gauge_overlay)
      imgui.PopStyleColor()

      imgui.Spacing()
      imgui.Text(f"Target: {cond.target_type.value} '{cond.name}'")
      imgui.Text(f"Readout: {live_str}")
      val_list_str = " ".join([f"{v:.2f}" for v in cond.values])
      imgui.Text(f"Condition: {cond.op.value.upper()} [{val_list_str}]")

      imgui.Spacing()
      imgui.Separator()
      if c_passed:
        imgui.TextColored(
            BlueprintColors.ACTIVE_GREEN, "Signal Out [o]================>"
        )
      else:
        imgui.TextColored(
            BlueprintColors.INACTIVE_GRAY, "Signal Out [o]---------------->"
        )

    _end_node_card()
    imgui.Spacing()

  def _draw_branch_node_card(
      self,
      stmt: IfStatement,
      behavior_name: str,
      stmt_idx: int,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> bool:
    """Renders a Branch Node Card with execution pins & evaluation pill."""
    is_true = True
    cond_desc = "No condition"
    children_evals: list[tuple[bool, str]] = []
    if stmt.if_condition:
      is_true, cond_desc, children_evals = self._evaluate_condition(
          stmt.if_condition, model, data
      )

    self._update_branch_transition(
        behavior_name, stmt_idx, is_true, cond_desc, float(data.time)
    )

    card_id = f"BranchNodeCard_{behavior_name}_{stmt_idx}"
    border_col = (
        BlueprintColors.ACTIVE_GREEN
        if is_true
        else BlueprintColors.BRANCH_FALSE
    )
    bg_col = BlueprintColors.CARD_NEUTRAL_BG

    if _begin_node_card(card_id, border_col, bg_col):
      _draw_node_banner(
          "[BRANCH: IF / ELSE]",
          "Conditional Logic Router",
          BlueprintColors.BRANCH_HEADER_BG,
          BlueprintColors.CYAN_ACCENT,
      )

      # Execution Input Pin
      imgui.TextColored(BlueprintColors.CYAN_ACCENT, "<====== [EXEC IN]")
      imgui.Spacing()

      # Condition Evaluation Pill
      imgui.Text("Condition Evaluation:")
      if is_true:
        imgui.PushStyleColor(imgui.Col.Button, BlueprintColors.BADGE_PASS_BG)
        imgui.PushStyleColor(imgui.Col.ButtonHovered, BlueprintColors.BADGE_PASS_BG)
        imgui.PushStyleColor(imgui.Col.ButtonActive, BlueprintColors.BADGE_PASS_BG)
        imgui.PushStyleColor(imgui.Col.Text, BlueprintColors.ACTIVE_GREEN)
        imgui.Button("[ CONDITION: PASS ]", imgui.Vec2(-1.0, 26.0))
        imgui.PopStyleColor(4)
      else:
        imgui.PushStyleColor(imgui.Col.Button, BlueprintColors.BADGE_FAIL_BG)
        imgui.PushStyleColor(imgui.Col.ButtonHovered, BlueprintColors.BADGE_FAIL_BG)
        imgui.PushStyleColor(imgui.Col.ButtonActive, BlueprintColors.BADGE_FAIL_BG)
        imgui.PushStyleColor(imgui.Col.Text, BlueprintColors.BRANCH_FALSE)
        imgui.Button("[ CONDITION: FAIL ]", imgui.Vec2(-1.0, 26.0))
        imgui.PopStyleColor(4)

      imgui.Spacing()
      imgui.TextWrapped(f"Expression: {cond_desc}")

      # Child pins for compound logic (AND / OR / NOT)
      if children_evals:
        imgui.Indent(8.0)
        for c_passed, c_summary in children_evals:
          c_color = (
              BlueprintColors.ACTIVE_GREEN
              if c_passed
              else BlueprintColors.BRANCH_FALSE
          )
          pill = "[PASS]" if c_passed else "[FAIL]"
          imgui.TextColored(c_color, f"{pill} {c_summary}")
        imgui.Unindent(8.0)

      imgui.Spacing()
      imgui.Separator()

      # Output Pins
      if is_true:
        imgui.TextColored(
            BlueprintColors.ACTIVE_GREEN, "TRUE  PIN [>] ==================>"
        )
        imgui.TextColored(
            BlueprintColors.ACTIVE_GREEN, "  FLOW: THEN Branch (ACTIVE)"
        )
        imgui.Spacing()
        imgui.TextColored(
            BlueprintColors.INACTIVE_GRAY, "FALSE PIN [ ] ------------------>"
        )
        imgui.TextDisabled("  FLOW: ELSE Branch (Bypassed)")
      else:
        imgui.TextColored(
            BlueprintColors.INACTIVE_GRAY, "TRUE  PIN [ ] ------------------>"
        )
        imgui.TextDisabled("  FLOW: THEN Branch (Bypassed)")
        imgui.Spacing()
        imgui.TextColored(
            BlueprintColors.BRANCH_FALSE, "FALSE PIN [>] ==================>"
        )
        imgui.TextColored(
            BlueprintColors.BRANCH_FALSE, "  FLOW: ELSE Branch (ACTIVE)"
        )

    _end_node_card()
    return is_true

  def _draw_action_node_card(
      self,
      act: ActionNode,
      is_active: bool,
      branch_name: str,
      action_idx: int,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> None:
    """Renders an Action Node Card showing commanded target vs live state."""
    val_str = " ".join([f"{v:.2f}" for v in act.values])
    _, live_readback = self._read_target_value(
        act.target_type, act.name, act.field, act.index, model, data
    )

    card_id = f"ActionCard_{act.name}_{act.field}_{branch_name}_{action_idx}"

    if is_active:
      if branch_name == "THEN":
        border_col = BlueprintColors.ACTIVE_GREEN
        bg_col = BlueprintColors.ACTIVE_BG_GREEN
        header_bg = BlueprintColors.ACTION_HEADER_ACTIVE_TRUE
        header_text = BlueprintColors.ACTIVE_GREEN
      else:
        border_col = BlueprintColors.BRANCH_FALSE
        bg_col = BlueprintColors.ACTIVE_BG_FALSE
        header_bg = BlueprintColors.ACTION_HEADER_ACTIVE_FALSE
        header_text = BlueprintColors.BRANCH_FALSE
      status_tag = "(ACTIVE)"
    else:
      border_col = BlueprintColors.INACTIVE_GRAY
      bg_col = BlueprintColors.DIM_BG
      header_bg = BlueprintColors.ACTION_HEADER_IDLE
      header_text = BlueprintColors.INACTIVE_GRAY
      status_tag = "(BYPASSED)"

    if _begin_node_card(card_id, border_col, bg_col):
      banner_title = (
          f"[ACTION: {act.target_type.value.upper()} {act.field.upper()}]"
      )
      banner_subtitle = f"{status_tag} Target: '{act.name}'"
      _draw_node_banner(banner_title, banner_subtitle, header_bg, header_text)

      # Execution Input Pin
      if is_active:
        imgui.TextColored(header_text, "<====== [EXEC IN: ACTIVE WIRE]")
      else:
        imgui.TextColored(
            BlueprintColors.INACTIVE_GRAY, "<------ [EXEC IN: IDLE WIRE]"
        )
      imgui.Spacing()

      # Commanded Target vs Current Live State
      imgui.Text(
          f"Command: {act.op.value.upper()} '{act.name}'.{act.field} = [{val_str}]"
      )
      imgui.Text(f"Live Readback: {live_readback}")

      # Specific hardware telemetry
      if act.target_type == TargetType.ACTUATOR:
        act_id = mujoco.mj_name2id(
            model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), act.name
        )
        if 0 <= act_id < model.nu:
          curr_ctrl = float(data.ctrl[act_id])
          cmd_ctrl = act.values[0] if act.values else 0.0
          delta = abs(cmd_ctrl - curr_ctrl)
          imgui.Text(
              f"Target Ctrl: {cmd_ctrl:.3f} | Actual Ctrl: {curr_ctrl:.3f}"
          )
          if is_active:
            imgui.TextColored(
                BlueprintColors.ACTIVE_GREEN,
                f"Actuator Status: [DRIVING CTRL] (diff={delta:.3f})",
            )
          else:
            imgui.TextDisabled("Actuator Status: [IDLE]")

      elif (
          act.target_type in (TargetType.GEOM, TargetType.SITE)
          and act.field == "rgba"
      ):
        imgui.Text(f"Commanded RGBA: [{val_str}]")
        if is_active:
          imgui.TextColored(
              BlueprintColors.ACTIVE_GREEN,
              "Visual Status: [RGBA APPLIED]",
          )
        else:
          imgui.TextDisabled("Visual Status: [UNCHANGED]")

      elif act.target_type == TargetType.VAR:
        curr_v = self._vars.get(act.name, 0.0)
        cmd_v = act.values[0] if act.values else 0.0
        imgui.Text(f"Variable State: cmd={cmd_v:.2f} | curr={curr_v:.2f}")

    _end_node_card()
    imgui.Spacing()

  def _draw_if_blueprint(
      self,
      stmt: IfStatement,
      behavior_name: str,
      stmt_idx: int,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> None:
    """Renders a visual Blueprint graph for an IfStatement flowing Left to Right."""
    pipeline_title = f"Blueprint Pipeline #{stmt_idx + 1}: If-Else Branch Execution Flow"
    imgui.SeparatorText(pipeline_title)

    table_id = f"BlueprintPipelineTable_{behavior_name}_{stmt_idx}"
    flags = (
        int(imgui.TableFlags.ScrollX)
        | int(imgui.TableFlags.BordersInnerV)
        | int(imgui.TableFlags.RowBg)
        | int(imgui.TableFlags.Resizable)
    )

    if imgui.BeginTable(table_id, 3, flags):
      imgui.TableSetupColumn(
          "1. Input / Trigger Telemetry",
          int(imgui.TableColumnFlags.WidthFixed),
          260.0,
      )
      imgui.TableSetupColumn(
          "2. Decision Node (Branch)",
          int(imgui.TableColumnFlags.WidthFixed),
          300.0,
      )
      imgui.TableSetupColumn(
          "3. Action Execution Targets",
          int(imgui.TableColumnFlags.WidthFixed),
          350.0,
      )
      imgui.TableHeadersRow()
      imgui.TableNextRow()

      # --- Column 0: Inputs & Telemetry ---
      imgui.TableNextColumn()
      leaf_conds = self._collect_leaf_conditions(stmt.if_condition)
      if not leaf_conds:
        card_id = f"DefaultInputCard_{behavior_name}_{stmt_idx}"
        if _begin_node_card(
            card_id,
            BlueprintColors.CARD_NEUTRAL_BORDER,
            BlueprintColors.CARD_NEUTRAL_BG,
        ):
          _draw_node_banner(
              "[EVENT: TICK / CONSTANT]",
              "Default Trigger",
              BlueprintColors.EVENT_HEADER_BG,
              BlueprintColors.GOLD_ACCENT,
          )
          imgui.Text("No input conditions specified.")
          imgui.Spacing()
          imgui.TextColored(
              BlueprintColors.ACTIVE_GREEN, "Signal Out [o]==============>"
          )
        _end_node_card()
      else:
        for c_idx, c in enumerate(leaf_conds):
          self._draw_input_node_card(c, c_idx, model, data)

      # --- Column 1: Decision Node (Branch) ---
      imgui.TableNextColumn()
      is_true = self._draw_branch_node_card(
          stmt, behavior_name, stmt_idx, model, data
      )

      # --- Column 2: Action Execution Targets ---
      imgui.TableNextColumn()
      # 1. THEN Branch Actions
      if is_true:
        imgui.TextColored(
            BlueprintColors.ACTIVE_GREEN,
            "====================[ TRUE / THEN WIRE: ACTIVE ]====================>",
        )
      else:
        imgui.TextColored(
            BlueprintColors.INACTIVE_GRAY,
            "--------------------[ TRUE / THEN WIRE: IDLE ]-------------------->",
        )

      if not stmt.then_actions:
        imgui.TextDisabled("  (No THEN actions)")
      else:
        for act_idx, act in enumerate(stmt.then_actions):
          self._draw_action_node_card(
              act,
              is_active=is_true,
              branch_name="THEN",
              action_idx=act_idx,
              model=model,
              data=data,
          )

      imgui.Spacing()
      imgui.Separator()

      # 2. ELSE Branch Actions
      if not is_true:
        imgui.TextColored(
            BlueprintColors.BRANCH_FALSE,
            "====================[ FALSE / ELSE WIRE: ACTIVE ]===================>",
        )
      else:
        imgui.TextColored(
            BlueprintColors.INACTIVE_GRAY,
            "--------------------[ FALSE / ELSE WIRE: IDLE ]-------------------->",
        )

      if not stmt.else_actions:
        imgui.TextDisabled("  (No ELSE actions)")
      else:
        for act_idx, act in enumerate(stmt.else_actions):
          self._draw_action_node_card(
              act,
              is_active=(not is_true),
              branch_name="ELSE",
              action_idx=act_idx,
              model=model,
              data=data,
          )

      imgui.EndTable()
    imgui.Spacing()

  def _draw_set_blueprint(
      self,
      act: ActionNode,
      stmt_idx: int,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> None:
    """Renders an unconditional Action Node in the Blueprint graph."""
    pipeline_title = f"Blueprint Pipeline #{stmt_idx + 1}: Unconditional Action"
    imgui.SeparatorText(pipeline_title)

    table_id = f"SetTable_{act.name}_{stmt_idx}"
    flags = (
        int(imgui.TableFlags.ScrollX)
        | int(imgui.TableFlags.BordersInnerV)
        | int(imgui.TableFlags.RowBg)
        | int(imgui.TableFlags.Resizable)
    )

    if imgui.BeginTable(table_id, 3, flags):
      imgui.TableSetupColumn(
          "1. Input / Trigger Telemetry",
          int(imgui.TableColumnFlags.WidthFixed),
          260.0,
      )
      imgui.TableSetupColumn(
          "2. Direct Pass",
          int(imgui.TableColumnFlags.WidthFixed),
          260.0,
      )
      imgui.TableSetupColumn(
          "3. Action Execution Target",
          int(imgui.TableColumnFlags.WidthFixed),
          350.0,
      )
      imgui.TableHeadersRow()
      imgui.TableNextRow()

      # Col 0: Input Trigger
      imgui.TableNextColumn()
      card_id = f"AlwaysTriggerCard_{stmt_idx}"
      if _begin_node_card(
          card_id,
          BlueprintColors.CYAN_ACCENT,
          BlueprintColors.CARD_NEUTRAL_BG,
      ):
        _draw_node_banner(
            "[EVENT: ON TICK]",
            "Always Active Trigger",
            BlueprintColors.EVENT_HEADER_BG,
            BlueprintColors.GOLD_ACCENT,
        )
        imgui.Text("Triggers unconditionally every frame.")
        imgui.Spacing()
        imgui.TextColored(
            BlueprintColors.ACTIVE_GREEN, "Exec Out [>] ==================>"
        )
      _end_node_card()

      # Col 1: Direct Pass Wire
      imgui.TableNextColumn()
      card_id = f"PassthroughCard_{stmt_idx}"
      if _begin_node_card(
          card_id,
          BlueprintColors.ACTIVE_GREEN,
          BlueprintColors.CARD_NEUTRAL_BG,
      ):
        _draw_node_banner(
            "[PASSTHROUGH ROUTE]",
            "Direct Execution Line",
            BlueprintColors.BRANCH_HEADER_BG,
            BlueprintColors.CYAN_ACCENT,
        )
        imgui.TextColored(BlueprintColors.CYAN_ACCENT, "<====== [EXEC IN]")
        imgui.Spacing()
        imgui.TextColored(
            BlueprintColors.ACTIVE_GREEN, "EXEC OUT [>] ==================>"
        )
      _end_node_card()

      # Col 2: Action Node Card
      imgui.TableNextColumn()
      imgui.TextColored(
          BlueprintColors.ACTIVE_GREEN,
          "====================[ ALWAYS ACTIVE WIRE ]====================>",
      )
      self._draw_action_node_card(
          act,
          is_active=True,
          branch_name="THEN",
          action_idx=stmt_idx,
          model=model,
          data=data,
      )

      imgui.EndTable()
    imgui.Spacing()

  def _draw_while_blueprint(
      self,
      stmt: WhileStatement,
      stmt_idx: int,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> None:
    """Renders a While loop node in the Blueprint graph."""
    pipeline_title = f"Blueprint Pipeline #{stmt_idx + 1}: While Loop Execution"
    imgui.SeparatorText(pipeline_title)

    table_id = f"WhileTable_{stmt_idx}"
    flags = (
        int(imgui.TableFlags.ScrollX)
        | int(imgui.TableFlags.BordersInnerV)
        | int(imgui.TableFlags.RowBg)
        | int(imgui.TableFlags.Resizable)
    )

    is_true = True
    cond_desc = "No condition"
    if stmt.condition:
      is_true, cond_desc, _ = self._evaluate_condition(
          stmt.condition, model, data
      )

    if imgui.BeginTable(table_id, 3, flags):
      imgui.TableSetupColumn(
          "1. Input / Condition",
          int(imgui.TableColumnFlags.WidthFixed),
          260.0,
      )
      imgui.TableSetupColumn(
          "2. While Loop Controller",
          int(imgui.TableColumnFlags.WidthFixed),
          280.0,
      )
      imgui.TableSetupColumn(
          "3. Loop Body Actions",
          int(imgui.TableColumnFlags.WidthFixed),
          350.0,
      )
      imgui.TableHeadersRow()
      imgui.TableNextRow()

      # Col 0: Input condition
      imgui.TableNextColumn()
      leaf_conds = self._collect_leaf_conditions(stmt.condition)
      for c_idx, c in enumerate(leaf_conds):
        self._draw_input_node_card(c, c_idx, model, data)

      # Col 1: While Loop Node
      imgui.TableNextColumn()
      card_id = f"WhileLoopCard_{stmt_idx}"
      border_col = (
          BlueprintColors.ACTIVE_GREEN
          if is_true
          else BlueprintColors.INACTIVE_GRAY
      )
      if _begin_node_card(card_id, border_col, BlueprintColors.CARD_NEUTRAL_BG):
        _draw_node_banner(
            "[LOOP: WHILE]",
            f"Limit: {stmt.max_iterations} iterations",
            BlueprintColors.BRANCH_HEADER_BG,
            BlueprintColors.CYAN_ACCENT,
        )
        imgui.Text(f"Condition: {cond_desc}")
        if is_true:
          imgui.TextColored(
              BlueprintColors.ACTIVE_GREEN,
              "LOOP BODY PIN [>] ==================>",
          )
        else:
          imgui.TextColored(
              BlueprintColors.INACTIVE_GRAY,
              "LOOP BODY PIN [ ] ------------------>",
          )
      _end_node_card()

      # Col 2: Loop Actions
      imgui.TableNextColumn()
      for act_idx, act in enumerate(stmt.actions):
        self._draw_action_node_card(
            act,
            is_active=is_true,
            branch_name="THEN",
            action_idx=act_idx,
            model=model,
            data=data,
        )

      imgui.EndTable()
    imgui.Spacing()

  def _draw_for_blueprint(
      self,
      stmt: ForStatement,
      stmt_idx: int,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> None:
    """Renders a For loop node in the Blueprint graph."""
    pipeline_title = f"Blueprint Pipeline #{stmt_idx + 1}: For Loop Execution"
    imgui.SeparatorText(pipeline_title)

    table_id = f"ForTable_{stmt_idx}"
    flags = (
        int(imgui.TableFlags.ScrollX)
        | int(imgui.TableFlags.BordersInnerV)
        | int(imgui.TableFlags.RowBg)
        | int(imgui.TableFlags.Resizable)
    )

    current_val = self._vars.get(stmt.var_name, stmt.from_val)

    if imgui.BeginTable(table_id, 3, flags):
      imgui.TableSetupColumn(
          "1. For Range Generator",
          int(imgui.TableColumnFlags.WidthFixed),
          260.0,
      )
      imgui.TableSetupColumn(
          "2. Loop Iterator",
          int(imgui.TableColumnFlags.WidthFixed),
          280.0,
      )
      imgui.TableSetupColumn(
          "3. Loop Body Actions",
          int(imgui.TableColumnFlags.WidthFixed),
          350.0,
      )
      imgui.TableHeadersRow()
      imgui.TableNextRow()

      # Col 0: Range Generator
      imgui.TableNextColumn()
      card_id = f"ForGenCard_{stmt_idx}"
      if _begin_node_card(
          card_id,
          BlueprintColors.CYAN_ACCENT,
          BlueprintColors.CARD_NEUTRAL_BG,
      ):
        _draw_node_banner(
            f"[FOR RANGE: '{stmt.var_name}']",
            f"Range: [{stmt.from_val} .. {stmt.to_val}]",
            BlueprintColors.EVENT_HEADER_BG,
            BlueprintColors.GOLD_ACCENT,
        )
        imgui.Text(f"Current Value: {current_val:.2f}")
        imgui.Text(f"Step Increment: {stmt.step:.2f}")
        imgui.Spacing()
        imgui.TextColored(
            BlueprintColors.ACTIVE_GREEN, "Iter Out [>] ==================>"
        )
      _end_node_card()

      # Col 1: Loop Iterator
      imgui.TableNextColumn()
      card_id = f"ForIterCard_{stmt_idx}"
      if _begin_node_card(
          card_id,
          BlueprintColors.ACTIVE_GREEN,
          BlueprintColors.CARD_NEUTRAL_BG,
      ):
        _draw_node_banner(
            "[FOR ITERATOR]",
            f"Var: {stmt.var_name}",
            BlueprintColors.BRANCH_HEADER_BG,
            BlueprintColors.CYAN_ACCENT,
        )
        imgui.TextColored(
            BlueprintColors.ACTIVE_GREEN,
            "STEP EXEC [>] ==================>",
        )
      _end_node_card()

      # Col 2: Actions
      imgui.TableNextColumn()
      for act_idx, act in enumerate(stmt.actions):
        self._draw_action_node_card(
            act,
            is_active=True,
            branch_name="THEN",
            action_idx=act_idx,
            model=model,
            data=data,
        )

      imgui.EndTable()
    imgui.Spacing()

  def _draw_action_node(
      self,
      act: ActionNode,
      is_active: bool,
      model: mujoco.MjModel,
      data: mujoco.MjData,
  ) -> None:
    """Legacy action node renderer for backward compatibility."""
    self._draw_action_node_card(
        act,
        is_active=is_active,
        branch_name="THEN",
        action_idx=0,
        model=model,
        data=data,
    )

  def _draw_variables_tab(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Draws variable table and monitored hardware states."""
    imgui.TextColored(BlueprintColors.CYAN_ACCENT, "Behavior Variables (<var>):")
    if not self._vars:
      imgui.TextDisabled("No variables defined.")
    else:
      flags = int(imgui.TableFlags.Borders) | int(imgui.TableFlags.RowBg)
      if imgui.BeginTable("VarsTable", 3, flags):
        imgui.TableSetupColumn("Variable Name")
        imgui.TableSetupColumn("Current Value")
        imgui.TableSetupColumn("Live Override")
        imgui.TableHeadersRow()

        for vname, vval in self._vars.items():
          imgui.TableNextColumn()
          imgui.Text(vname)
          imgui.TableNextColumn()
          imgui.Text(f"{vval:.3f}")
          imgui.TableNextColumn()
          if imgui.Button(f"+1.0##{vname}"):
            self._vars[vname] += 1.0
          imgui.SameLine()
          if imgui.Button(f"-1.0##{vname}"):
            self._vars[vname] -= 1.0
          imgui.SameLine()
          if imgui.Button(f"Reset##{vname}"):
            self._vars[vname] = 0.0

        imgui.EndTable()

    imgui.Spacing()
    imgui.Separator()
    imgui.TextColored(BlueprintColors.CYAN_ACCENT, "Monitored Joint Angles (Live Qpos):")
    jflags = int(imgui.TableFlags.Borders) | int(imgui.TableFlags.RowBg)
    if imgui.BeginTable("JointsTable", 4, jflags):
      imgui.TableSetupColumn("Joint Name")
      imgui.TableSetupColumn("ID")
      imgui.TableSetupColumn("Position (rad)")
      imgui.TableSetupColumn("Velocity (rad/s)")
      imgui.TableHeadersRow()

      for j in range(min(model.njnt, 15)):
        jname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_JOINT), j) or f"joint_{j}"
        adr = model.jnt_qposadr[j]
        dof = model.jnt_dofadr[j]
        imgui.TableNextColumn()
        imgui.Text(jname)
        imgui.TableNextColumn()
        imgui.Text(str(j))
        imgui.TableNextColumn()
        imgui.Text(f"{data.qpos[adr]:.3f}")
        imgui.TableNextColumn()
        imgui.Text(f"{data.qvel[dof]:.3f}")

      imgui.EndTable()

  def _draw_log_tab(self) -> None:
    """Draws live state transition log."""
    imgui.TextColored(BlueprintColors.CYAN_ACCENT, "State Transition History:")
    imgui.SameLine()
    if imgui.Button("Clear Log"):
      self._transition_log.clear()

    if not self._transition_log:
      imgui.TextDisabled("No state transitions recorded yet. Interact with the asset to trigger rules.")
      return

    flags = int(imgui.TableFlags.Borders) | int(imgui.TableFlags.RowBg) | int(imgui.TableFlags.Resizable)
    if imgui.BeginTable("LogTable", 4, flags):
      imgui.TableSetupColumn("Sim Time", 0, 70)
      imgui.TableSetupColumn("Behavior", 0, 100)
      imgui.TableSetupColumn("Transition", 0, 90)
      imgui.TableSetupColumn("Trigger Cause")
      imgui.TableHeadersRow()

      for entry in reversed(self._transition_log):
        imgui.TableNextColumn()
        imgui.Text(f"{entry.sim_time:.3f} s")
        imgui.TableNextColumn()
        imgui.Text(entry.behavior_name)
        imgui.TableNextColumn()
        if "THEN" in entry.new_state:
          imgui.TextColored(BlueprintColors.ACTIVE_GREEN, f"-> {entry.new_state}")
        else:
          imgui.TextColored(BlueprintColors.BRANCH_FALSE, f"-> {entry.new_state}")
        imgui.TableNextColumn()
        imgui.Text(entry.active_trigger)

      imgui.EndTable()

  def _draw_bytecode_tab(self) -> None:
    """Draws disassembled Level 1 bytecode instructions."""
    imgui.TextColored(BlueprintColors.CYAN_ACCENT, "Level 1 Flat Bytecode VM Disassembly:")
    imgui.TextDisabled("Linear instruction array evaluated at native speed without tree-walk overhead.")

    if not self._bytecode:
      imgui.TextDisabled("No bytecode instructions compiled.")
      return

    flags = int(imgui.TableFlags.Borders) | int(imgui.TableFlags.RowBg)
    if imgui.BeginTable("BytecodeTable", 5, flags):
      imgui.TableSetupColumn("PC", 0, 40)
      imgui.TableSetupColumn("Opcode", 0, 100)
      imgui.TableSetupColumn("Jump Target", 0, 80)
      imgui.TableSetupColumn("Operand")
      imgui.TableSetupColumn("Description")
      imgui.TableHeadersRow()

      for instr in self._bytecode:
        imgui.TableNextColumn()
        imgui.Text(f"#{instr.pc:03d}")
        imgui.TableNextColumn()
        if "False" in instr.op.value:
          imgui.TextColored(BlueprintColors.BRANCH_FALSE, instr.op.value)
        elif "True" in instr.op.value:
          imgui.TextColored(BlueprintColors.ACTIVE_GREEN, instr.op.value)
        elif "Action" in instr.op.value:
          imgui.TextColored(BlueprintColors.GOLD_ACCENT, instr.op.value)
        else:
          imgui.Text(instr.op.value)

        imgui.TableNextColumn()
        imgui.Text(f"#{instr.target_pc:03d}" if instr.target_pc >= 0 else "---")
        imgui.TableNextColumn()
        imgui.Text(instr.operand)
        imgui.TableNextColumn()
        imgui.TextDisabled(instr.comment)

      imgui.EndTable()

  def _draw_xml_tab(self) -> None:
    """Draws raw MJCF behavior XML."""
    imgui.TextColored(BlueprintColors.CYAN_ACCENT, "Raw MJCF Behavior Definitions:")
    for b in self._behaviors:
      imgui.TextColored(BlueprintColors.GOLD_ACCENT, f"Behavior: {b.name}")
      imgui.BeginChild(f"xml_{b.name}", imgui.Vec2(0, 150), True)
      imgui.TextUnformatted(b.raw_xml)
      imgui.EndChild()
      imgui.Spacing()
