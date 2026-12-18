cmake_minimum_required(VERSION 3.16)
project(planning LANGUAGES CXX)

# The collision and search kernels run in the planner's timer budget.
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBZIP REQUIRED IMPORTED_TARGET libzip)

# Use the SDK shipped with the same MuJoCo module as the Python adapters.
execute_process(
  COMMAND "${Python3_EXECUTABLE}" -c
    "import importlib.util, pathlib; print(pathlib.Path(importlib.util.find_spec('mujoco').origin).parent)"
  RESULT_VARIABLE mujoco_probe_result
  OUTPUT_VARIABLE MUJOCO_ROOT
  OUTPUT_STRIP_TRAILING_WHITESPACE)
if(NOT mujoco_probe_result EQUAL 0)
  message(FATAL_ERROR "The MuJoCo Python package with its native SDK is required")
endif()
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h PATHS "${MUJOCO_ROOT}/include"
  NO_DEFAULT_PATH REQUIRED)
find_library(MUJOCO_LIBRARY NAMES libmujoco.so.3.1.6
  PATHS "${MUJOCO_ROOT}" NO_DEFAULT_PATH REQUIRED)
add_library(mujoco::mujoco SHARED IMPORTED)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}")

add_library(planning_core STATIC
  src/collision/collision_context.cpp
  src/collision/collision_recovery.cpp
  src/collision/human_capsule_monitor.cpp
  src/collision/collision_filter.cpp
  src/collision/obstacle_scene.cpp
  src/collision/human_geometry.cpp
  src/planner_modes.cpp
  src/planning_manager.cpp
  src/path/execution_state.cpp
  src/planning_runtime.cpp
  src/planning_safety.cpp
  src/graph/route_coordinator.cpp
  src/planning_config.cpp
  src/path_planner.cpp
  src/rrt/rrt_connect.cpp
  src/rrt/rrt_session.cpp
  src/rrt/rrt_worker.cpp
  src/rrt/rrt_trace.cpp
  src/rrt/rrt_fallback.cpp
  src/rrt/rrt_coordinator.cpp
  src/rrt/clearance_preference.cpp
  src/path/goal_selection.cpp
  src/path/goal_search.cpp
  src/path/execution_progress.cpp
  src/path/path_validation.cpp
  src/path/recovery_paths.cpp
  src/graph/joint_graph.cpp
  src/graph/roadmap_data.cpp
  src/graph/a_star.cpp
  src/graph/dijkstra.cpp
  src/graph/roadmap_search.cpp
  src/graph/roadmap_route.cpp
  src/graph/roadmap_collision.cpp
  src/graph/graph_search.cpp)
target_link_libraries(planning_core PUBLIC Eigen3::Eigen mujoco::mujoco Threads::Threads yaml-cpp PRIVATE PkgConfig::LIBZIP)
target_compile_features(planning_core PUBLIC cxx_std_17)
target_include_directories(planning_core PUBLIC include)
set_target_properties(planning_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Legacy fixtures need the old callback API. Keep it out of the default module.
# Both flavors have the same module name and must be built in separate installs.
option(PLANNING_BUILD_LEGACY_TEST_BRIDGE "Build bindings for legacy comparison fixtures" OFF)
if(PLANNING_BUILD_LEGACY_TEST_BRIDGE)
  pybind11_add_module(cra_planning_native
    test/legacy_bindings/module.cpp
    test/legacy_bindings/clearance_bindings.cpp
    test/legacy_bindings/collision_payload.cpp
    test/legacy_bindings/goal_bindings.cpp
    test/legacy_bindings/human_collision_bindings.cpp
    test/legacy_bindings/path_validation_bindings.cpp
    test/legacy_bindings/planning_cycle_bindings.cpp
    test/legacy_bindings/roadmap_bindings.cpp
    test/legacy_bindings/rrt_coordinator_bindings.cpp
    test/legacy_bindings/rrt_worker_bindings.cpp
    test/legacy_bindings/runtime_bindings.cpp
    test/legacy_bindings/runtime_state_bindings.cpp
  )
else()
  pybind11_add_module(cra_planning_native
    src/bindings/module.cpp
    src/bindings/visualization_bindings.cpp
    src/bindings/research_bindings.cpp)
endif()
target_link_libraries(cra_planning_native PRIVATE planning_core)
set_target_properties(cra_planning_native PROPERTIES INSTALL_RPATH "${MUJOCO_ROOT}")
ament_get_python_install_dir(python_install_dir)
install(TARGETS cra_planning_native LIBRARY DESTINATION ${python_install_dir})

add_executable(planning_node src/planning_node.cpp)
target_link_libraries(planning_node planning_core nlohmann_json::nlohmann_json)
ament_target_dependencies(planning_node rclcpp geometry_msgs sensor_msgs std_msgs trajectory_msgs visualization_msgs msgs)
set_target_properties(planning_node PROPERTIES INSTALL_RPATH "${MUJOCO_ROOT}")
foreach(tool IN ITEMS collision_filter path_planner)
  add_executable(${tool} src/planning_tools.cpp)
  target_link_libraries(${tool} PRIVATE planning_core)
  set_target_properties(${tool} PROPERTIES INSTALL_RPATH "${MUJOCO_ROOT}")
  install(TARGETS ${tool} RUNTIME DESTINATION lib/${PROJECT_NAME})
endforeach()
install(TARGETS planning_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_python_install_package(planning)
function(install_python_tool executable module)
  configure_file(cmake/python_tool.in ${CMAKE_CURRENT_BINARY_DIR}/tools/${executable} @ONLY)
  install(PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/tools/${executable} DESTINATION lib/${PROJECT_NAME})
endfunction()
install_python_tool(planning_debug planning.visualization.debug_node)
install_python_tool(rrt_replay planning.diagnostics.rrt_replay)
install_python_tool(generate_workspace planning.offline.generate_workspace)
install_python_tool(generate_gng planning.offline.gng_workspace)
install_python_tool(visualize_workspace planning.offline.visualize_workspace)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
