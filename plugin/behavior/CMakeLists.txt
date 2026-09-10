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

set(MUJOCO_BEHAVIOR_INCLUDE
    ${CMAKE_CURRENT_SOURCE_DIR}/../..
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../include
)

set(MUJOCO_BEHAVIOR_SRCS
    behavior.cc
    behavior.h
    behavior_parser.cc
    behavior_parser.h
    behavior_runtime.cc
    behavior_runtime.h
    behavior_types.cc
    behavior_types.h
    register.cc
)

add_library(behavior SHARED)
target_sources(behavior PRIVATE ${MUJOCO_BEHAVIOR_SRCS})
target_include_directories(behavior PRIVATE ${MUJOCO_BEHAVIOR_INCLUDE})
target_link_libraries(behavior PRIVATE mujoco tinyxml2)
target_compile_options(
  behavior
  PRIVATE ${AVX_COMPILE_OPTIONS}
          ${MUJOCO_MACOS_COMPILE_OPTIONS}
          ${EXTRA_COMPILE_OPTIONS}
          ${MUJOCO_CXX_FLAGS}
)
target_link_options(
  behavior
  PRIVATE
  ${MUJOCO_MACOS_LINK_OPTIONS}
  ${EXTRA_LINK_OPTIONS}
)
